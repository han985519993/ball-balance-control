import csv
import math
import queue
import random
import sys
import threading
import time
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

from collect_data import MotorStatus, parse_motor_status, parse_vision_line


CSV_FIELDS = [
    "wall_time_s",
    "relative_time_s",
    "row_type",
    "episode_id",
    "phase",
    "target_x_cm",
    "x_raw_cm",
    "x_filtered_cm",
    "vx_filtered_cm_s",
    "error_cm",
    "integral_error_cm_s",
    "vision_source_time_s",
    "vision_rx_time_s",
    "vision_age_s",
    "command",
    "controller_motor_target",
    "neutral_motor_position",
    "motor_current",
    "motor_target",
    "motor_moving",
    "motor_speed",
    "task_elapsed_s",
    "success",
    "note",
]

VISION_RECOVERY_EDGE_CM = 7.0
VISION_RECOVERY_TILT_STEPS = 18
VISION_RECOVERY_DRIVE_S = 1.2
VISION_RECOVERY_TIMEOUT_S = 6.0
MAX_MOTOR_QUEUE_PER_TICK = 80
MAX_VISION_QUEUE_PER_TICK = 160
CENTER_PID_MAX_STEPS = 360
CENTER_PID_KP = 18.0
CENTER_PID_KI = 0.0
CENTER_PID_KD = 8.0
CENTER_PID_INTEGRAL_LIMIT = 12.0
CENTER_PID_MIN_ACTIVE_STEPS = 70
CENTER_PID_MID_ACTIVE_STEPS = 120
CENTER_PID_STRONG_ACTIVE_STEPS = 220
CENTER_PID_MIN_ACTIVE_ERROR_CM = 0.12
CENTER_PID_MIN_ACTIVE_SPEED_CM_S = 2.00
CENTER_INTEGRATE_MAX_SPEED_CM_S = 2.2
CENTER_PREDICT_MAX_CM = 10.5
CENTER_PHYSICAL_COMMAND_SIGN = -1.0
CENTER_HOLD_SPEED_CM_S = 0.45
CENTER_STUCK_ENTRY_CM = 0.65
CENTER_STUCK_SPEED_CM_S = 0.55
CENTER_CORE_CM = 1.20
CENTER_DYNAMIC_CM = 3.00
CENTER_PULSE_FIRST_STEPS = 320
CENTER_PULSE_INCREMENT_STEPS = 70
CENTER_PULSE_MAX_STEPS = 560
CENTER_PULSE_MIN_S = 0.12
CENTER_PULSE_MAX_S = 0.16
CENTER_PULSE_RELEASE_MOVE_CM = 0.12
CENTER_PULSE_RELEASE_SPEED_CM_S = 0.65
CENTER_PULSE_OBSERVE_S = 0.22
CENTER_BRAKE_STEPS = 260
CENTER_BRAKE_LIMIT_STEPS = 260
CENTER_BRAKE_S = 0.22
CENTER_DAMP_STEPS = 120
CENTER_DAMP_SPEED_CM_S = 0.45
CENTER_FAST_BRAKE_SPEED_CM_S = 1.8
CENTER_FAST_BRAKE_ENTRY_CM = 0.40
CENTER_FINE_KX = 70.0
CENTER_FINE_KV = 280.0
CENTER_COARSE_KX = 135.0
CENTER_COARSE_KV = 75.0
EDGE_ESCAPE_ENTER_CM = 99.0
EDGE_ESCAPE_EXIT_CM = 98.0
EDGE_ESCAPE_FIRST_STEPS = 320
EDGE_ESCAPE_STEP_INCREMENT = 40
EDGE_ESCAPE_MAX_STEPS = 560
EDGE_ESCAPE_PULSE_S = 0.14
EDGE_ESCAPE_OBSERVE_S = 0.18
EDGE_ESCAPE_CENTER_VX_CM_S = 1.2
VISION_DEAD_RECKON_MAX_S = 0.22
BRAKE_SETTLE_SPEED_CM_S = 1.5
TRAINING_PERTURB_KP = 10.0
TRAINING_PERTURB_KD = 3.0
TRAINING_PERTURB_STATIC_STEPS = 8.0
TRAINING_PERTURB_STATIC_ERROR_CM = 0.5
TRAINING_PERTURB_STATIC_SPEED_CM_S = 0.35
TRAINING_PERTURB_MAX_STEPS = 55
TRAINING_PERTURB_TARGET_MIN_CM = 2.0
TRAINING_PERTURB_TARGET_MAX_CM = 3.5
TRAINING_PERTURB_MIN_TRAVEL_CM = 1.5
TRAINING_PERTURB_TOLERANCE_CM = 0.25
TRAINING_PERTURB_MAX_SPEED_CM_S = 1.0
TRAINING_PERTURB_TIMEOUT_S = 12.0


def clamp(value, low, high):
    return max(low, min(high, value))


def round_away_from_zero(value):
    if value == 0:
        return 0
    return int(math.copysign(math.floor(abs(value) + 0.5), value))


def brake_phase_complete(x, vx, target_x, tolerance):
    in_target_band = abs(target_x - x) <= tolerance
    if target_x > 0:
        reversed_on_target_side = x > 0.0 and vx <= 0.0
    else:
        reversed_on_target_side = x < 0.0 and vx >= 0.0
    return (
        in_target_band and abs(vx) <= BRAKE_SETTLE_SPEED_CM_S
    ) or reversed_on_target_side


def compute_center_pid_target(
    *,
    x,
    vx,
    integral_error,
    neutral_position,
    direction_sign,
    max_offset_steps,
    kp=CENTER_PID_KP,
    ki=CENTER_PID_KI,
    kd=CENTER_PID_KD,
):
    error = -x
    offset = direction_sign * (
        kp * error
        + ki * integral_error
        - kd * vx
    )
    abs_x = abs(x)
    min_active_steps = 0
    if abs_x >= 2.50:
        min_active_steps = CENTER_PID_STRONG_ACTIVE_STEPS
    elif abs_x >= 1.20:
        min_active_steps = CENTER_PID_MID_ACTIVE_STEPS
    elif abs_x >= 0.60:
        min_active_steps = CENTER_PID_MIN_ACTIVE_STEPS
    if (
        abs_x >= CENTER_PID_MIN_ACTIVE_ERROR_CM
        and abs(vx) <= CENTER_PID_MIN_ACTIVE_SPEED_CM_S
        and abs(offset) < min_active_steps
    ):
        offset = math.copysign(min_active_steps, error * direction_sign)
    offset_limit = min(CENTER_PID_MAX_STEPS, max_offset_steps)
    offset_steps = clamp(
        round_away_from_zero(offset),
        -offset_limit,
        offset_limit,
    )
    return neutral_position + offset_steps


def choose_random_training_target(current_x, rng=None):
    rng = rng or random
    for _ in range(20):
        magnitude = rng.uniform(
            TRAINING_PERTURB_TARGET_MIN_CM,
            TRAINING_PERTURB_TARGET_MAX_CM,
        )
        target = magnitude if rng.random() < 0.5 else -magnitude
        if current_x is None or abs(target - current_x) >= TRAINING_PERTURB_MIN_TRAVEL_CM:
            return round(target, 2)

    direction = -1.0 if current_x is not None and current_x > 0.0 else 1.0
    return direction * TRAINING_PERTURB_TARGET_MAX_CM


def compute_pid_motor_target(
    *,
    target_x,
    x,
    vx,
    neutral_position,
    kff,
    kp,
    ki,
    kd,
    integral_error,
    direction_sign,
    max_offset_steps,
):
    error = target_x - x
    offset = direction_sign * (kff * target_x + kp * error + ki * integral_error - kd * vx)
    offset_steps = clamp(round_away_from_zero(offset), -max_offset_steps, max_offset_steps)
    return neutral_position + offset_steps


def compute_training_perturb_target(
    *,
    target_x,
    x,
    vx,
    neutral_position,
    direction_sign,
    max_offset_steps,
):
    error = target_x - x
    offset = direction_sign * (
        TRAINING_PERTURB_KP * error - TRAINING_PERTURB_KD * vx
    )
    if (
        abs(error) >= TRAINING_PERTURB_STATIC_ERROR_CM
        and abs(vx) <= TRAINING_PERTURB_STATIC_SPEED_CM_S
    ):
        offset += (
            direction_sign
            * math.copysign(TRAINING_PERTURB_STATIC_STEPS, error)
        )
    offset_limit = min(TRAINING_PERTURB_MAX_STEPS, max_offset_steps)
    offset_steps = clamp(
        round_away_from_zero(offset),
        -offset_limit,
        offset_limit,
    )
    return neutral_position + offset_steps


def open_serial_port(port_name, baudrate):
    port = serial.Serial()
    port.port = port_name
    port.baudrate = baudrate
    port.timeout = 0.05
    port.write_timeout = 0.1
    port.dtr = False
    port.rts = False
    port.open()
    port.setDTR(False)
    port.setRTS(False)
    port.reset_input_buffer()
    return port


class AutoBalanceApp(tk.Tk):
    def __init__(self, forced_neutral_position=None):
        super().__init__()
        self.title("Ball Balance Auto Controller")
        self.geometry("1220x780")
        self.minsize(1080, 700)

        self.motor_port = None
        self.vision_port = None
        self.forced_neutral_position = forced_neutral_position
        self.pending_auto_start_logged = False
        self.stop_event = threading.Event()
        self.motor_queue = queue.Queue()
        self.vision_queue = queue.Queue()

        self.connected = False
        self.motor_status = MotorStatus()
        self.startup_motor_position = None
        self.neutral_motor_position = None
        self.controller_motor_target = None
        self.last_sent_motor_target = None
        self.last_control_mono = None
        self.integral_error = 0.0
        self.previous_control_error = None
        self.force_direct_control = False
        self.last_pos_poll_mono = None
        self.last_manual_status_request_mono = 0.0

        self.x_raw = None
        self.x_filtered = None
        self.vx_filtered = 0.0
        self.last_filter_x = None
        self.last_filter_source_time = None
        self.last_filter_rx_mono = None
        self.last_valid_vision_mono = None
        self.last_valid_vision_wall = None
        self.last_vision_source_time = None
        self.vision_sequence = 0
        self.last_control_vision_sequence = -1
        self.rejected_vision_count = 0
        self.boundary_over_count = 0
        self.unparsed_vision_count = 0

        self.mode = "monitor"
        self.phase = "monitor"
        self.target_x = 0.0
        self.episode_id = 0
        self.completed_episodes = 0
        self.successful_episodes = 0
        self.failed_episodes = 0
        self.phase_started_mono = None
        self.stable_since_mono = None
        self.center_hold_announced = False
        self.task_started_mono = None
        self.next_episode_mono = None
        self.center_retry_count = 0
        self.edge_unstick_dir = None
        self.edge_unstick_best = None
        self.edge_unstick_timer = 0.0
        self.edge_unstick_started_mono = None
        self.edge_unstick_magnitude = EDGE_ESCAPE_FIRST_STEPS
        self.edge_unstick_last_x = None
        self.center_sm_state = "idle"
        self.center_sm_started_mono = None
        self.center_sm_dir = 0
        self.center_sm_motion_dir = 0
        self.center_sm_base_x = 0.0
        self.center_sm_magnitude = CENTER_PULSE_FIRST_STEPS
        self.training_direction = 1
        self.training_return_started_mono = None
        self.training_result_recorded = False

        self.csv_file = None
        self.csv_writer = None
        self.start_wall = None
        self.start_mono = None
        self.plot_points = deque(maxlen=1000)
        self.last_flush_mono = None

        self._build_ui()
        self.refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(25, self._tick)

    def _build_ui(self):
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        left = ttk.Frame(self, padding=10)
        left.grid(row=0, column=0, sticky="ns")
        right = ttk.Frame(self, padding=(0, 10, 10, 10))
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)

        ttk.Label(left, text="串口连接").grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(left, text="电机 STM32").grid(row=1, column=0, sticky="w", pady=(8, 2))
        self.motor_combo = ttk.Combobox(left, width=20, state="readonly")
        self.motor_combo.grid(row=1, column=1, sticky="ew", pady=(8, 2))
        ttk.Label(left, text="视觉 Maix").grid(row=2, column=0, sticky="w", pady=2)
        self.vision_combo = ttk.Combobox(left, width=20, state="readonly")
        self.vision_combo.grid(row=2, column=1, sticky="ew", pady=2)
        ttk.Button(left, text="刷新串口", command=self.refresh_ports).grid(
            row=3, column=0, columnspan=2, sticky="ew", pady=(4, 10)
        )

        self.motor_baud_var = tk.StringVar(value="115200")
        self.vision_baud_var = tk.StringVar(value="115200")
        self.motor_speed_var = tk.StringVar(value="800")
        self.kp_var = tk.StringVar(value="14.0")
        self.ki_var = tk.StringVar(value="0.3")
        self.kd_var = tk.StringVar(value="32.0")
        self.kff_var = tk.StringVar(value="0.00")
        self.integral_limit_var = tk.StringVar(value="12.0")
        self.direction_var = tk.StringVar(value="1")
        self.max_motor_offset_var = tk.StringVar(value="560")
        self.absolute_motor_limit_var = tk.StringVar(value="900")
        self.control_period_var = tk.StringVar(value="0.05")
        self.normal_slew_rate_var = tk.StringVar(value="2500")
        self.target_tolerance_var = tk.StringVar(value="0.9")
        self.center_tolerance_var = tk.StringVar(value="0.50")
        self.hold_time_var = tk.StringVar(value="0.25")
        self.task_timeout_var = tk.StringVar(value="5.0")
        self.brake_lookahead_var = tk.StringVar(value="0.60")
        self.center_brake_lookahead_var = tk.StringVar(value="0.12")
        self.center_timeout_var = tk.StringVar(value="30.0")
        self.episode_limit_var = tk.StringVar(value="6")
        self.max_vision_age_var = tk.StringVar(value="1.00")
        self.max_x_jump_var = tk.StringVar(value="9.0")
        self.soft_x_limit_var = tk.StringVar(value="11.5")
        self.hard_x_limit_var = tk.StringVar(value="13.0")

        ttk.Label(left, text="控制参数").grid(row=4, column=0, columnspan=2, sticky="w", pady=(2, 4))
        row = 5
        controls = [
            ("电机速度 steps/s", self.motor_speed_var),
            ("Kp", self.kp_var),
            ("Ki", self.ki_var),
            ("Kd", self.kd_var),
            ("PID slew rate steps/s", self.normal_slew_rate_var),
            ("目标前馈 Kff", self.kff_var),
            ("积分限幅 cm*s", self.integral_limit_var),
            ("方向符号", self.direction_var),
            ("最大电机偏移", self.max_motor_offset_var),
            ("启动位置安全范围", self.absolute_motor_limit_var),
            ("控制周期 s", self.control_period_var),
            ("目标容差 cm", self.target_tolerance_var),
            ("中心容差 cm", self.center_tolerance_var),
            ("稳定时间 s", self.hold_time_var),
            ("任务超时 s", self.task_timeout_var),
            ("预测刹车时间 s", self.brake_lookahead_var),
            ("回中刹车提前 s", self.center_brake_lookahead_var),
            ("归中超时 s", self.center_timeout_var),
            ("自动轮数", self.episode_limit_var),
            ("视觉最大年龄 s", self.max_vision_age_var),
            ("X 最大跳变 cm", self.max_x_jump_var),
            ("X 软边界 cm", self.soft_x_limit_var),
            ("X 硬边界 cm", self.hard_x_limit_var),
        ]
        for label, variable in controls:
            ttk.Label(left, text=label).grid(row=row, column=0, sticky="w", pady=1)
            ttk.Entry(left, textvariable=variable, width=12).grid(row=row, column=1, sticky="ew", pady=1)
            row += 1

        ttk.Label(left, text="输出 CSV").grid(row=row, column=0, columnspan=2, sticky="w", pady=(10, 2))
        row += 1
        self.output_var = tk.StringVar(
            value=str(Path("data") / time.strftime("auto_balance_%Y%m%d_%H%M%S.csv"))
        )
        ttk.Entry(left, textvariable=self.output_var, width=28).grid(row=row, column=0, columnspan=2, sticky="ew")
        row += 1
        ttk.Button(left, text="选择文件", command=self.choose_output).grid(
            row=row, column=0, columnspan=2, sticky="ew", pady=(3, 10)
        )
        row += 1

        self.connect_btn = ttk.Button(left, text="连接并监听", command=self.connect_ports)
        self.connect_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        self.center_btn = ttk.Button(left, text="持续自动归中", command=self.start_centering, state="disabled")
        self.center_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        self.center_training_btn = ttk.Button(
            left, text="开始回中训练", command=self.start_center_training, state="disabled"
        )
        self.center_training_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        self.auto_btn = ttk.Button(left, text="开始自动任务", command=self.start_auto_task, state="disabled")
        self.auto_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        self.stop_btn = ttk.Button(left, text="停止电机", command=self.stop_control, state="disabled")
        self.stop_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        self.disconnect_btn = ttk.Button(left, text="断开串口", command=self.disconnect_ports, state="disabled")
        self.disconnect_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)

        status = ttk.LabelFrame(right, text="实时状态", padding=8)
        status.grid(row=0, column=0, sticky="ew")
        for col in range(4):
            status.columnconfigure(col, weight=1)
        self.x_label = ttk.Label(status, text="x: --")
        self.x_label.grid(row=0, column=0, sticky="w")
        self.vx_label = ttk.Label(status, text="vx: --")
        self.vx_label.grid(row=0, column=1, sticky="w")
        self.target_label = ttk.Label(status, text="target: --")
        self.target_label.grid(row=0, column=2, sticky="w")
        self.phase_label = ttk.Label(status, text="phase: monitor")
        self.phase_label.grid(row=0, column=3, sticky="w")
        self.motor_label = ttk.Label(status, text="motor: --")
        self.motor_label.grid(row=1, column=0, columnspan=2, sticky="w", pady=(4, 0))
        self.episode_label = ttk.Label(status, text="episode: 0")
        self.episode_label.grid(row=1, column=2, sticky="w", pady=(4, 0))
        self.result_label = ttk.Label(status, text="success/fail: 0/0")
        self.result_label.grid(row=1, column=3, sticky="w", pady=(4, 0))

        self.canvas = tk.Canvas(right, bg="#111827", height=390, highlightthickness=0)
        self.canvas.grid(row=1, column=0, sticky="nsew", pady=(10, 10))
        self.canvas.bind("<Configure>", lambda _event: self.draw_plot())

        log_frame = ttk.LabelFrame(right, text="日志", padding=6)
        log_frame.grid(row=2, column=0, sticky="nsew")
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, height=12, wrap="word")
        self.log_text.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(log_frame, command=self.log_text.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=scroll.set)

    def refresh_ports(self):
        if list_ports is None:
            return
        ports = [item.device for item in list_ports.comports()]
        self.motor_combo["values"] = ports
        self.vision_combo["values"] = ports
        if self.motor_combo.get() not in ports:
            self.motor_combo.set("")
        if self.vision_combo.get() not in ports:
            self.vision_combo.set("")

        if not self.motor_combo.get():
            for preferred in ("COM23", "COM21"):
                if preferred in ports:
                    self.motor_combo.set(preferred)
                    break
            if ports and not self.motor_combo.get():
                self.motor_combo.set(ports[0])

        if not self.vision_combo.get():
            for preferred in ("COM22", "COM21"):
                if preferred in ports and preferred != self.motor_combo.get():
                    self.vision_combo.set(preferred)
                    break
            if not self.vision_combo.get():
                for port in ports:
                    if port != self.motor_combo.get():
                        self.vision_combo.set(port)
                        break

    def choose_output(self):
        path = filedialog.asksaveasfilename(
            title="保存自动控制数据",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile=Path(self.output_var.get()).name,
        )
        if path:
            self.output_var.set(path)

    def read_parameters(self):
        params = {
            "motor_baud": int(self.motor_baud_var.get()),
            "vision_baud": int(self.vision_baud_var.get()),
            "motor_speed": int(self.motor_speed_var.get()),
            "kp": float(self.kp_var.get()),
            "ki": float(self.ki_var.get()),
            "kd": float(self.kd_var.get()),
            "kff": float(self.kff_var.get()),
            "integral_limit": float(self.integral_limit_var.get()),
            "direction_sign": int(self.direction_var.get()),
            "max_motor_offset": int(self.max_motor_offset_var.get()),
            "absolute_motor_limit": int(self.absolute_motor_limit_var.get()),
            "control_period": float(self.control_period_var.get()),
            "normal_slew_rate": float(self.normal_slew_rate_var.get()),
            "target_tolerance": float(self.target_tolerance_var.get()),
            "center_tolerance": float(self.center_tolerance_var.get()),
            "hold_time": float(self.hold_time_var.get()),
            "task_timeout": float(self.task_timeout_var.get()),
            "brake_lookahead": float(self.brake_lookahead_var.get()),
            "center_brake_lookahead": float(self.center_brake_lookahead_var.get()),
            "center_timeout": float(self.center_timeout_var.get()),
            "episode_limit": int(self.episode_limit_var.get()),
            "max_vision_age": float(self.max_vision_age_var.get()),
            "max_x_jump": float(self.max_x_jump_var.get()),
            "soft_x_limit": float(self.soft_x_limit_var.get()),
            "hard_x_limit": float(self.hard_x_limit_var.get()),
        }
        if params["direction_sign"] not in (-1, 1):
            raise ValueError("方向符号只能是 1 或 -1")
        if params["max_motor_offset"] < 1 or params["max_motor_offset"] > 2000:
            raise ValueError("最大电机偏移必须在 1 到 160 步之间")
        if params["absolute_motor_limit"] < params["max_motor_offset"]:
            raise ValueError("启动位置安全范围不能小于最大电机偏移")
        if params["control_period"] < 0.05:
            raise ValueError("控制周期不能小于 0.05 秒")
        if params["normal_slew_rate"] <= 0:
            raise ValueError("PID slew rate must be greater than zero")
        if params["integral_limit"] <= 0:
            raise ValueError("积分限幅必须大于 0")
        if params["soft_x_limit"] >= params["hard_x_limit"]:
            raise ValueError("X 软边界必须小于硬边界")
        if params["episode_limit"] < 0:
            raise ValueError("自动轮数不能为负数，0 表示无限循环")
        return params

    def connect_ports(self):
        if self.connected:
            return
        preserved_neutral_position = self.neutral_motor_position
        if serial is None:
            messagebox.showerror("缺少依赖", "请先安装 pyserial")
            return
        if not self.motor_combo.get() or not self.vision_combo.get():
            messagebox.showwarning("串口未选择", "请选择电机和视觉串口")
            return
        if self.motor_combo.get() == self.vision_combo.get():
            messagebox.showwarning("串口错误", "电机和视觉不能使用同一个串口")
            return

        try:
            self.params = self.read_parameters()
            self.motor_port = open_serial_port(
                self.motor_combo.get(),
                self.params["motor_baud"],
            )
            self.vision_port = open_serial_port(
                self.vision_combo.get(),
                self.params["vision_baud"],
            )
        except Exception as exc:
            for port in (self.motor_port, self.vision_port):
                try:
                    if port:
                        port.close()
                except Exception:
                    pass
            self.motor_port = None
            self.vision_port = None
            messagebox.showerror("连接失败", str(exc))
            return

        out_path = Path(self.output_var.get())
        out_path.parent.mkdir(parents=True, exist_ok=True)
        self.csv_file = out_path.open("w", newline="", encoding="utf-8")
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=CSV_FIELDS)
        self.csv_writer.writeheader()

        self.stop_event.clear()
        self.motor_queue = queue.Queue()
        self.vision_queue = queue.Queue()
        self.motor_status = MotorStatus()
        self.startup_motor_position = None
        self.neutral_motor_position = preserved_neutral_position
        self.controller_motor_target = None
        self.last_sent_motor_target = None
        self.last_control_mono = None
        self.integral_error = 0.0
        self.previous_control_error = None
        self.force_direct_control = False
        self.last_pos_poll_mono = None
        self.reset_vision_filter()
        self.mode = "monitor"
        self.phase = "monitor"
        self.target_x = 0.0
        self.episode_id = 0
        self.completed_episodes = 0
        self.successful_episodes = 0
        self.failed_episodes = 0
        self.phase_started_mono = time.perf_counter()
        self.center_hold_announced = False
        self.task_started_mono = None
        self.next_episode_mono = None
        self.center_retry_count = 0
        self.training_direction = 1
        self.training_return_started_mono = None
        self.training_result_recorded = False
        self.plot_points.clear()
        self.start_wall = time.time()
        self.start_mono = time.perf_counter()
        self.last_flush_mono = self.start_mono

        threading.Thread(
            target=self.serial_reader,
            args=(self.motor_port, self.motor_queue, "motor"),
            daemon=True,
        ).start()
        threading.Thread(
            target=self.serial_reader,
            args=(self.vision_port, self.vision_queue, "vision"),
            daemon=True,
        ).start()

        self.connected = True
        self.connect_btn.configure(state="disabled")
        self.center_btn.configure(state="normal")
        self.center_training_btn.configure(state="normal")
        self.auto_btn.configure(state="normal")
        self.stop_btn.configure(state="normal")
        self.disconnect_btn.configure(state="normal")
        self.send_motor(f"SPEED {self.params['motor_speed']}", record=False)
        self.send_motor("POS?", record=False)
        self.write_row("start", note="connected in monitor-only mode; motor has not moved")
        self.log(
            f"已连接：电机 {self.motor_combo.get()}，视觉 {self.vision_combo.get()}。"
            "当前只监听，点击自动归中后才会驱动电机。"
        )

    def disconnect_ports(self):
        if not self.connected:
            return
        self.stop_control()
        self.stop_event.set()
        self.connected = False
        for port in (self.motor_port, self.vision_port):
            try:
                if port:
                    port.close()
            except Exception:
                pass
        self.motor_port = None
        self.vision_port = None
        if self.csv_file:
            self.csv_file.flush()
            self.csv_file.close()
        self.csv_file = None
        self.csv_writer = None
        self.connect_btn.configure(state="normal")
        self.center_btn.configure(state="disabled")
        self.center_training_btn.configure(state="disabled")
        self.auto_btn.configure(state="disabled")
        self.stop_btn.configure(state="disabled")
        self.disconnect_btn.configure(state="disabled")
        self.log("串口已断开。")

    def reset_vision_filter(self):
        self.x_raw = None
        self.x_filtered = None
        self.vx_filtered = 0.0
        self.last_filter_x = None
        self.last_filter_source_time = None
        self.last_filter_rx_mono = None
        self.last_valid_vision_mono = None
        self.last_valid_vision_wall = None
        self.last_vision_source_time = None
        self.vision_sequence = 0
        self.last_control_vision_sequence = -1
        self.rejected_vision_count = 0
        self.boundary_over_count = 0
        self.unparsed_vision_count = 0
        self.last_no_ball_mono = None
        self.no_ball_count = 0
        self.vision_recovery_started_mono = None
        self.vision_recovery_drive_released = False
        self.vision_recovery_previous_phase = None
        self.vision_recovery_previous_target_x = 0.0

    def serial_reader(self, port, out_queue, label):
        while not self.stop_event.is_set():
            try:
                raw = port.readline()
            except Exception as exc:
                out_queue.put((time.time(), time.perf_counter(), f"# error={label}:{exc}"))
                return
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                out_queue.put((time.time(), time.perf_counter(), line))

    def send_motor(self, command, *, record=True):
        if not self.motor_port:
            return False
        try:
            self.motor_port.write((command.strip() + "\n").encode("utf-8"))
        except Exception as exc:
            self.log(f"发送电机命令失败：{exc}")
            self.enter_pause("motor write failed", send_stop=False)
            return False
        if record:
            self.write_row("action_event", command=command)
        return True

    def reset_center_state_machine(self):
        self.center_sm_state = "idle"
        self.center_sm_started_mono = None
        self.center_sm_dir = 0
        self.center_sm_motion_dir = 0
        self.center_sm_base_x = 0.0
        self.center_sm_magnitude = CENTER_PULSE_FIRST_STEPS

    def start_centering(self):
        if not self.ready_for_control():
            return
        self.prepare_provisional_neutral()
        self.center_retry_count = 0
        self.center_hold_announced = False
        self.reset_center_state_machine()
        self.mode = "centering"
        self.set_phase("center", 0.0, "manual automatic centering started")
        self.log("开始持续自动归中，目标 x=0 cm；手动停止前会一直保持。")

    def start_center_training(self):
        if not self.ready_for_control():
            return
        self.prepare_provisional_neutral()
        self.mode = "center_training"
        self.episode_id = 1
        self.completed_episodes = 0
        self.successful_episodes = 0
        self.failed_episodes = 0
        self.training_return_started_mono = None
        self.training_result_recorded = False
        self.begin_random_training_perturb("center training started; random disturbance has priority")

    def begin_random_training_perturb(self, note):
        target = choose_random_training_target(self.x_filtered)
        self.training_direction = 1 if target >= self.x_filtered else -1
        self.set_phase("training_perturb", target, note)
        self.log(
            f"回中训练第 {self.episode_id} 轮：优先随机扰动到 {target:+.2f} cm。"
        )

    def start_auto_task(self):
        if not self.ready_for_control():
            return
        try:
            self.params = self.read_parameters()
        except ValueError as exc:
            messagebox.showerror("参数错误", str(exc))
            return
        self.mode = "auto"
        self.prepare_provisional_neutral()
        self.center_retry_count = 0
        self.episode_id = 1
        self.completed_episodes = 0
        self.successful_episodes = 0
        self.failed_episodes = 0
        self.task_started_mono = None
        self.next_episode_mono = None
        self.set_phase("center_before", 0.0, "automatic task started")
        self.log("自动任务已启动：先归中，然后执行 +5 cm → -5 cm → 归中。")

    def ready_for_control(self):
        if not self.connected:
            return False
        try:
            self.params = self.read_parameters()
        except ValueError as exc:
            messagebox.showerror("参数错误", str(exc))
            return False
        now = time.perf_counter()
        if self.neutral_motor_position is None:
            if now - self.last_manual_status_request_mono >= 0.8:
                self.last_manual_status_request_mono = now
                self.log("No STM32 POS status yet. Sent POS? again; check the motor COM port and board USB-UART.")
                self.send_motor("POS?", record=False)
            return False
        if self.last_valid_vision_mono is None or now - self.last_valid_vision_mono > self.params["max_vision_age"]:
            self.log("No fresh vision x data yet. Keeping monitor mode and not driving the motor.")
            return False
        if self.neutral_motor_position is None:
            messagebox.showwarning("等待电机", "还没有收到 STM32 的 POS? 状态")
            self.send_motor("POS?", record=False)
            return False
        if self.last_valid_vision_mono is None or now - self.last_valid_vision_mono > self.params["max_vision_age"]:
            messagebox.showwarning("等待视觉", "当前没有新鲜的小球位置数据")
            return False
        return True

    def wait_for_auto_start(self, action_name):
        if not self.connected:
            self.after(250, self.wait_for_auto_start, action_name)
            return
        now = time.perf_counter()
        vision_ready = (
            self.last_valid_vision_mono is not None
            and now - self.last_valid_vision_mono <= self.params["max_vision_age"]
        )
        if self.neutral_motor_position is not None and vision_ready:
            self.pending_auto_start_logged = False
            getattr(self, action_name)()
            return
        if not self.pending_auto_start_logged:
            self.pending_auto_start_logged = True
            self.log("自动启动正在等待有效的小球位置，期间不会驱动电机。")
        self.after(250, self.wait_for_auto_start, action_name)

    def stop_control(self):
        if not self.connected:
            return
        was_active = self.mode != "monitor"
        self.mode = "monitor"
        self.phase = "monitor"
        self.target_x = 0.0
        self.stable_since_mono = None
        self.center_hold_announced = False
        self.task_started_mono = None
        self.next_episode_mono = None
        self.vision_recovery_started_mono = None
        self.reset_center_state_machine()
        self.controller_motor_target = self.motor_status.current
        self.last_sent_motor_target = None
        self.send_motor("STOP")
        if was_active:
            self.log("自动控制已停止，STM32 已收到 STOP。")

    def enter_pause(self, reason, *, send_stop=True, return_neutral=False):
        if self.mode == "monitor" and self.phase == "paused":
            return
        self.mode = "monitor"
        self.phase = "paused"
        self.stable_since_mono = None
        self.center_hold_announced = False
        self.task_started_mono = None
        self.next_episode_mono = None
        self.vision_recovery_started_mono = None
        self.reset_center_state_machine()
        pause_command = ""
        if return_neutral and self.neutral_motor_position is not None:
            pause_command = f"GOTO {self.neutral_motor_position}"
            self.controller_motor_target = self.neutral_motor_position
            self.send_motor(pause_command, record=False)
            self.last_sent_motor_target = self.neutral_motor_position
        elif send_stop:
            self.send_motor("STOP", record=False)
            pause_command = "STOP"
        self.write_row("safety_event", note=reason, command=pause_command)
        self.log(f"安全暂停：{reason}")

    def set_phase(self, phase, target_x, note=""):
        self.phase = phase
        self.target_x = target_x
        self.phase_started_mono = time.perf_counter()
        self.stable_since_mono = None
        self.integral_error = 0.0
        self.previous_control_error = None
        self.last_control_mono = None
        self.last_control_vision_sequence = -1
        self.edge_unstick_dir = None
        self.edge_unstick_best = None
        self.edge_unstick_timer = 0.0
        self.edge_unstick_started_mono = None
        self.edge_unstick_magnitude = EDGE_ESCAPE_FIRST_STEPS
        self.edge_unstick_last_x = None
        if phase == "center":
            self.center_hold_announced = False
        if phase in ("plus_brake", "minus", "minus_brake"):
            self.force_direct_control = True
        self.write_row("phase_event", note=note)

    def process_queues(self):
        motor_items = 0
        while motor_items < MAX_MOTOR_QUEUE_PER_TICK and not self.motor_queue.empty():
            motor_items += 1
            rx_wall, rx_mono, line = self.motor_queue.get_nowait()
            if line.startswith("# error="):
                self.enter_pause(line, send_stop=False)
                continue
            parse_motor_status(self.motor_status, line, rx_wall, rx_mono)
            if line.startswith("POS ") and self.startup_motor_position is None:
                self.startup_motor_position = self.motor_status.current
                if self.forced_neutral_position is not None:
                    self.neutral_motor_position = self.forced_neutral_position
                elif self.neutral_motor_position is None:
                    self.neutral_motor_position = self.motor_status.current
                self.controller_motor_target = self.motor_status.current
                self.last_sent_motor_target = self.motor_status.target
                self.log(
                    f"电机启动位置为 {self.startup_motor_position} 步，"
                    f"本次使用中性位置 {self.neutral_motor_position} 步，不执行 ZERO。"
                )
            self.write_row("motor_event", note=line)

        vision_items = 0
        while vision_items < MAX_VISION_QUEUE_PER_TICK and not self.vision_queue.empty():
            vision_items += 1
            rx_wall, rx_mono, line = self.vision_queue.get_nowait()
            if line.startswith("# error="):
                self.enter_pause(line, send_stop=False)
                continue
            if line.startswith("# status=no_ball"):
                self.last_no_ball_mono = rx_mono
                self.no_ball_count += 1
                self.dead_reckon_vision(rx_wall, rx_mono, line)
                if self.no_ball_count == 1 or self.no_ball_count % 10 == 0:
                    self.write_row("vision_status", note=line)
                continue
            parsed = parse_vision_line(line)
            if parsed is None:
                self.unparsed_vision_count += 1
                if self.unparsed_vision_count <= 8 or self.unparsed_vision_count % 50 == 0:
                    self.log(f"视觉原始数据未识别[{self.unparsed_vision_count}]: {line[:120]}")
                    self.write_row("vision_status", note=f"unparsed: {line[:200]}")
                continue
            if self.unparsed_vision_count:
                self.log(f"视觉数据已恢复，可解析 x。之前未识别 {self.unparsed_vision_count} 行。")
                self.unparsed_vision_count = 0
            x, source_time = parsed

            if abs(x) >= self.params["hard_x_limit"]:
                self.boundary_over_count += 1
                if self.boundary_over_count >= 3:
                    self.enter_pause(f"x reached hard boundary: {x:.3f} cm")
                continue
            self.boundary_over_count = 0

            recovering = self.phase == "vision_recovery"
            if (
                not recovering
                and self.x_raw is not None
                and abs(x - self.x_raw) > self.params["max_x_jump"]
            ):
                self.rejected_vision_count += 1
                self.dead_reckon_vision(rx_wall, rx_mono, f"rejected vision jump raw={x:.3f}")
                if self.rejected_vision_count <= 5 or self.rejected_vision_count % 20 == 0:
                    self.log(f"忽略视觉跳变：last={self.x_raw:.3f}, raw={x:.3f}")
                continue
            self.rejected_vision_count = 0
            self.no_ball_count = 0
            self.last_no_ball_mono = None
            if recovering:
                self.x_raw = None
                self.x_filtered = None
                self.vx_filtered = 0.0
                self.last_filter_x = None
                self.last_filter_source_time = None
                self.last_filter_rx_mono = None
            self.accept_vision(x, source_time, rx_wall, rx_mono)
            self.write_row("vision_event")

    def start_vision_recovery(self, now):
        if (
            self.x_filtered is None
            or abs(self.x_filtered) < VISION_RECOVERY_EDGE_CM
            or self.last_no_ball_mono is None
            or now - self.last_no_ball_mono > 0.6
            or self.neutral_motor_position is None
        ):
            return False

        self.vision_recovery_previous_phase = self.phase
        self.vision_recovery_previous_target_x = self.target_x
        self.set_phase("vision_recovery", 0.0, "ball lost near edge; recovery started")
        self.vision_recovery_started_mono = now
        self.vision_recovery_drive_released = False
        direction_to_center = 1 if self.x_filtered > 0 else -1
        target = self.neutral_motor_position + (
            self.params["direction_sign"]
            * direction_to_center
            * VISION_RECOVERY_TILT_STEPS
        )
        low, high = self.motor_command_limits(center_control_phase=center_control_phase)
        target = int(clamp(target, low, high))
        self.controller_motor_target = target
        self.last_sent_motor_target = target
        self.send_motor(f"GOTO {target}")
        self.log(
            f"边缘丢球自动找回：最后 x={self.x_filtered:+.2f} cm，"
            f"电机短时前往 {target} 步。"
        )
        return True

    def update_vision_recovery(self, now):
        if (
            self.last_valid_vision_mono is not None
            and self.vision_recovery_started_mono is not None
            and self.last_valid_vision_mono >= self.vision_recovery_started_mono
        ):
            previous_phase = self.vision_recovery_previous_phase
            self.vision_recovery_started_mono = None
            if self.mode == "center_training":
                if previous_phase in ("training_perturb", "training_center", "training_wait"):
                    next_phase = previous_phase
                else:
                    next_phase = "training_center"
                next_target = (
                    self.vision_recovery_previous_target_x
                    if next_phase == "training_perturb"
                    else 0.0
                )
                if next_phase == "training_perturb":
                    self.training_direction = (
                        1 if next_target >= self.x_filtered else -1
                    )
            elif self.mode == "centering":
                next_phase = "center"
                next_target = 0.0
            elif previous_phase in ("center_before", "center_after"):
                next_phase = previous_phase
                next_target = 0.0
            else:
                next_phase = "center_after"
                next_target = 0.0
            self.set_phase(next_phase, next_target, "vision recovered; resuming control")
            self.log(f"已重新识别小球：x={self.x_filtered:+.2f} cm，继续自动归中。")
            return

        elapsed = now - self.vision_recovery_started_mono
        if elapsed >= VISION_RECOVERY_DRIVE_S and not self.vision_recovery_drive_released:
            self.vision_recovery_drive_released = True
            self.controller_motor_target = self.neutral_motor_position
            self.last_sent_motor_target = self.neutral_motor_position
            self.send_motor(f"GOTO {self.neutral_motor_position}")
            self.log("找回扰动结束，电机回中性位置并等待视觉。")
        if elapsed >= VISION_RECOVERY_TIMEOUT_S:
            self.enter_pause("ball not recovered after edge vision loss", return_neutral=True)

    def accept_vision(self, x, source_time, rx_wall, rx_mono):
        previous_x = self.last_filter_x
        dt = None
        if (
            source_time is not None
            and self.last_filter_source_time is not None
            and source_time > self.last_filter_source_time
        ):
            dt = source_time - self.last_filter_source_time
        elif self.last_filter_rx_mono is not None and rx_mono > self.last_filter_rx_mono:
            dt = rx_mono - self.last_filter_rx_mono

        self.x_raw = x
        if self.x_filtered is None:
            self.x_filtered = x
        else:
            fast_motion_phase = self.phase in (
                "plus",
                "plus_brake",
                "minus",
                "minus_brake",
            )
            position_alpha = 0.70
            self.x_filtered = position_alpha * x + (1.0 - position_alpha) * self.x_filtered

        if previous_x is not None and dt is not None and 0.01 <= dt <= 0.25:
            instant_vx = clamp((x - previous_x) / dt, -50.0, 50.0)
            velocity_alpha = 0.45
            self.vx_filtered = velocity_alpha * instant_vx + (1.0 - velocity_alpha) * self.vx_filtered

        self.last_filter_x = x
        self.last_filter_source_time = source_time
        self.last_filter_rx_mono = rx_mono
        self.last_valid_vision_mono = rx_mono
        self.last_valid_vision_wall = rx_wall
        self.last_vision_source_time = source_time
        self.vision_sequence += 1
        if self.start_mono is not None:
            self.plot_points.append((rx_mono - self.start_mono, self.x_filtered, self.target_x))

    def dead_reckon_vision(self, rx_wall, rx_mono, note):
        if (
            self.x_filtered is None
            or self.last_valid_vision_mono is None
            or rx_mono <= self.last_valid_vision_mono
        ):
            return False
        dt = rx_mono - self.last_valid_vision_mono
        if dt <= 0.0 or dt > VISION_DEAD_RECKON_MAX_S:
            return False
        predicted = clamp(
            self.x_filtered + self.vx_filtered * dt,
            -self.params["hard_x_limit"],
            self.params["hard_x_limit"],
        )
        self.x_raw = predicted
        self.x_filtered = predicted
        self.last_filter_x = predicted
        self.last_filter_rx_mono = rx_mono
        if self.last_filter_source_time is not None:
            self.last_filter_source_time += dt
        self.last_valid_vision_mono = rx_mono
        self.last_valid_vision_wall = rx_wall
        self.vision_sequence += 1
        if self.start_mono is not None:
            self.plot_points.append((rx_mono - self.start_mono, self.x_filtered, self.target_x))
        self.write_row("vision_dead_reckon", note=note)
        return True

    def update_state_machine(self, now):
        if self.mode not in ("centering", "auto", "center_training"):
            return
        if self.x_filtered is None:
            return
        if now - self.last_valid_vision_mono > self.params["max_vision_age"]:
            self.enter_pause("vision data timeout")
            return

        if abs(self.x_filtered) >= self.params["soft_x_limit"]:
            if self.mode == "auto" and self.phase not in ("center_after", "center_before"):
                self.finish_episode(False, "soft x boundary reached")
                self.set_phase("center_after", 0.0, "recovering from soft boundary")
            elif self.mode == "centering":
                self.target_x = 0.0
            elif self.mode == "center_training" and self.phase != "training_center":
                self.training_return_started_mono = now
                self.training_result_recorded = False
                self.set_phase("training_center", 0.0, "soft boundary; returning to center")

        if self.mode == "center_training":
            self.update_center_training(now)
            return

        if self.mode == "centering":
            stable = self.phase_is_stable(
                now,
                self.params["center_tolerance"],
                self.params["hold_time"],
                0.8,
            )
            if stable and not self.center_hold_announced:
                self.center_hold_announced = True
                self.log("小球已进入中心，持续保持控制仍在运行。")
                self.write_row(
                    "control_event",
                    note="continuous centering entered hold state",
                )
            elif not stable and self.center_hold_announced:
                self.center_hold_announced = False
                self.log("检测到小球偏离中心，继续自动回中。")
                self.write_row(
                    "control_event",
                    note="continuous centering detected a disturbance",
                )
            return

        if self.phase in ("plus", "plus_brake", "minus", "minus_brake", "hold_minus") and self.task_started_mono is not None:
            if now - self.task_started_mono > self.params["task_timeout"]:
                self.finish_episode(False, "task exceeded time limit")
                self.set_phase("center_after", 0.0, "recovering after timeout")
                return

        if self.phase == "center_before":
            if self.phase_is_stable(now, self.params["center_tolerance"], self.params["hold_time"], 0.8):
                self.task_started_mono = now
                self.set_phase("plus", 5.0, "center stable; moving to +5 cm")
                self.log(f"第 {self.episode_id} 轮：中心稳定，开始前往 +5 cm。")
            elif now - self.phase_started_mono > self.params["center_timeout"]:
                self.retry_centering_or_pause("could not establish center before task")

        elif self.phase == "plus":
            predicted_x = self.x_filtered + max(self.vx_filtered, 0.0) * self.params["brake_lookahead"]
            if predicted_x >= 5.0 - self.params["target_tolerance"]:
                self.set_phase("plus_brake", -5.0, "predictive braking before +5 cm")
                self.log(f"第 {self.episode_id} 轮：开始预测刹车，等待经过 +5 cm。")

        elif self.phase == "plus_brake":
            reached_plus_band = self.x_filtered >= 5.0 - self.params["target_tolerance"]
            crossed_and_reversing = self.x_filtered >= 4.0 and self.vx_filtered <= 0.0
            if reached_plus_band or crossed_and_reversing:
                self.integral_error = 0.0
                self.set_phase("minus", -5.0, "+5 cm reached; reversing to -5 cm")
                self.log(f"第 {self.episode_id} 轮：到达 +5 cm，开始折返。")

        elif self.phase == "minus":
            predicted_x = self.x_filtered + min(self.vx_filtered, 0.0) * self.params["brake_lookahead"]
            if predicted_x <= -5.0 + self.params["target_tolerance"]:
                self.set_phase("minus_brake", 5.0, "predictive braking before -5 cm")
                self.log(f"第 {self.episode_id} 轮：接近 -5 cm，开始反向刹车。")

        elif self.phase == "minus_brake":
            reached_minus_band = self.x_filtered <= -5.0 + self.params["target_tolerance"]
            crossed_and_reversing = self.x_filtered <= -4.0 and self.vx_filtered >= 0.0
            if reached_minus_band or crossed_and_reversing:
                self.integral_error = 0.0
                self.set_phase("hold_minus", -5.0, "braking completed; holding -5 cm")
                self.log(f"第 {self.episode_id} 轮：刹车完成，开始稳定在 -5 cm。")

        elif self.phase == "hold_minus":
            if self.phase_is_stable(now, self.params["target_tolerance"], self.params["hold_time"], 0.8):
                elapsed = now - self.task_started_mono
                self.finish_episode(True, f"task completed in {elapsed:.3f}s")
                self.center_retry_count = 0
                self.set_phase("center_after", 0.0, "task success; returning to center")
                self.log(f"第 {self.episode_id} 轮成功，用时 {elapsed:.3f} 秒，开始自动归中。")

        elif self.phase == "center_after":
            if self.phase_is_stable(now, self.params["center_tolerance"], self.params["hold_time"], 0.8):
                self.send_neutral_target()
                if self.params["episode_limit"] > 0 and self.completed_episodes >= self.params["episode_limit"]:
                    self.mode = "monitor"
                    self.set_phase("monitor", 0.0, "requested episode count completed")
                    self.log("自动任务轮数已经完成。")
                else:
                    self.episode_id += 1
                    self.task_started_mono = None
                    self.set_phase("center_before", 0.0, "starting next automatic episode")
                    self.log(f"准备第 {self.episode_id} 轮。")
            elif now - self.phase_started_mono > self.params["center_timeout"]:
                self.retry_centering_or_pause("could not return ball to center")

    def phase_is_stable(self, now, tolerance, hold_time, max_abs_vx):
        error = self.target_x - self.x_filtered
        stable = abs(error) <= tolerance and abs(self.vx_filtered) <= max_abs_vx
        if not stable:
            self.stable_since_mono = None
            return False
        if self.stable_since_mono is None:
            self.stable_since_mono = now
            return False
        return now - self.stable_since_mono >= hold_time

    def finish_episode(self, success, note):
        self.completed_episodes += 1
        if success:
            self.successful_episodes += 1
        else:
            self.failed_episodes += 1
            self.log(f"第 {self.episode_id} 轮失败：{note}，开始自动恢复中心。")
        self.write_row("episode_result", success=int(success), note=note)

    def update_controller(self, now):
        if self.mode not in ("centering", "auto", "center_training"):
            return
        if self.neutral_motor_position is None or self.x_filtered is None:
            return
        if self.last_valid_vision_mono is None or now - self.last_valid_vision_mono > self.params["max_vision_age"]:
            self.enter_pause("vision became stale before control output")
            return
        if self.vision_sequence == self.last_control_vision_sequence:
            return
        if self.last_control_mono is not None and now - self.last_control_mono < self.params["control_period"]:
            return

        center_control_phase = self.phase in (
            "center",
            "center_before",
            "center_after",
            "training_center",
            "training_wait",
        )
        if center_control_phase:
            desired = self.compute_center_motor_target(now)
            self.force_direct_control = True
        elif self.phase == "training_perturb":
            desired = compute_training_perturb_target(
                target_x=self.target_x,
                x=self.x_filtered,
                vx=self.vx_filtered,
                neutral_position=self.neutral_motor_position,
                direction_sign=self.params["direction_sign"],
                max_offset_steps=self.params["max_motor_offset"],
            )
            self.force_direct_control = True
        else:
            error = self.target_x - self.x_filtered
            control_dt = 0.0 if self.last_control_mono is None else now - self.last_control_mono
            if self.previous_control_error is not None and error * self.previous_control_error < 0:
                self.integral_error *= 0.25
            if abs(error) <= self.params["center_tolerance"]:
                self.integral_error *= 0.8
            elif control_dt > 0:
                self.integral_error = clamp(
                    self.integral_error + error * control_dt,
                    -self.params["integral_limit"],
                    self.params["integral_limit"],
                )
            self.previous_control_error = error

            desired = compute_pid_motor_target(
                target_x=self.target_x,
                x=self.x_filtered,
                vx=self.vx_filtered,
                neutral_position=self.neutral_motor_position,
                kff=self.params["kff"],
                kp=self.params["kp"],
                ki=self.params["ki"],
                kd=self.params["kd"],
                integral_error=self.integral_error,
                direction_sign=self.params["direction_sign"],
                max_offset_steps=self.params["max_motor_offset"],
            )
            # The travel phases need the full position-PID output immediately;
            # the step-rate slew limit is useful for generic slow control but
            # prevents the ball from leaving the static-friction zone.
            self.force_direct_control = True
        low, high = self.motor_command_limits()
        desired = clamp(desired, low, high)

        if self.controller_motor_target is None:
            self.controller_motor_target = self.motor_status.target
        if center_control_phase:
            pass
        elif not self.force_direct_control:
            control_dt = (
                self.params["control_period"]
                if self.last_control_mono is None
                else now - self.last_control_mono
            )
            effective_dt = min(control_dt, self.params["control_period"])
            max_step_change = max(
                1,
                round_away_from_zero(self.params["normal_slew_rate"] * effective_dt),
            )
            desired = clamp(
                desired,
                self.controller_motor_target - max_step_change,
                self.controller_motor_target + max_step_change,
            )
        self.force_direct_control = False
        self.controller_motor_target = int(desired)
        self.last_control_mono = now
        self.last_control_vision_sequence = self.vision_sequence

        if self.last_sent_motor_target != self.controller_motor_target:
            command = f"GOTO {self.controller_motor_target}"
            if self.send_motor(command):
                self.last_sent_motor_target = self.controller_motor_target

    def compute_center_motor_target(self, now):
        level = self.neutral_motor_position
        x = self.x_filtered
        vx = self.vx_filtered
        abs_x = abs(x)
        abs_vx = abs(vx)
        max_offset = min(self.params["max_motor_offset"], CENTER_PULSE_MAX_STEPS)

        def safe_target(offset, limit):
            offset = clamp(round_away_from_zero(offset), -limit, limit)
            return level + offset

        # Safe centering controller. With direction_sign=1:
        # x > 0 => positive target, x < 0 => negative target.
        if abs_x >= EDGE_ESCAPE_ENTER_CM:
            escape_dir = self.params["direction_sign"] * (1 if x > 0.0 else -1)
            moving_to_center = x * vx < -EDGE_ESCAPE_CENTER_VX_CM_S
            if self.edge_unstick_dir != escape_dir or self.edge_unstick_started_mono is None:
                self.edge_unstick_dir = escape_dir
                self.edge_unstick_started_mono = now
                self.edge_unstick_best = abs_x
                self.edge_unstick_magnitude = EDGE_ESCAPE_FIRST_STEPS
                self.integral_error = 0.0
                self.previous_control_error = None
            if moving_to_center:
                self.edge_unstick_started_mono = None
                return level
            elapsed = now - self.edge_unstick_started_mono
            if elapsed <= EDGE_ESCAPE_PULSE_S:
                return safe_target(
                    escape_dir * self.edge_unstick_magnitude,
                    min(max_offset, EDGE_ESCAPE_MAX_STEPS),
                )
            if elapsed <= EDGE_ESCAPE_PULSE_S + EDGE_ESCAPE_OBSERVE_S:
                return level
            if self.edge_unstick_best is None or abs_x >= self.edge_unstick_best - 0.12:
                self.edge_unstick_magnitude = min(
                    self.edge_unstick_magnitude + EDGE_ESCAPE_STEP_INCREMENT,
                    EDGE_ESCAPE_MAX_STEPS,
                )
            else:
                self.edge_unstick_magnitude = EDGE_ESCAPE_FIRST_STEPS
            self.edge_unstick_best = abs_x
            self.edge_unstick_started_mono = now
            return level

        if abs_x <= self.params["center_tolerance"] and abs_vx <= CENTER_HOLD_SPEED_CM_S:
            self.center_sm_state = "idle"
            self.edge_unstick_started_mono = None
            self.integral_error = 0.0
            self.previous_control_error = None
            return level

        if abs_x < EDGE_ESCAPE_EXIT_CM:
            self.edge_unstick_dir = None
            self.edge_unstick_best = None
            self.edge_unstick_started_mono = None
            self.edge_unstick_magnitude = EDGE_ESCAPE_FIRST_STEPS

        lookahead = clamp(self.params["center_brake_lookahead"], 0.05, 0.18)
        predicted_x = clamp(
            x + vx * lookahead,
            -CENTER_PREDICT_MAX_CM,
            CENTER_PREDICT_MAX_CM,
        )
        vx_for_d = clamp(vx, -8.0, 8.0)
        offset = self.params["direction_sign"] * (
            self.params["kp"] * predicted_x + self.params["kd"] * vx_for_d
        )

        if abs_x < 1.2:
            limit = min(max_offset, 80)
        elif abs_x < 3.0:
            limit = min(max_offset, 160)
        elif abs_x < 7.0:
            limit = min(max_offset, 260)
        else:
            limit = min(max_offset, 360)

        if abs_vx < 0.45:
            if abs_x > 3.0 and abs(offset) < 180:
                offset = self.params["direction_sign"] * math.copysign(180, x)
            elif abs_x > 1.2 and abs(offset) < 110:
                offset = self.params["direction_sign"] * math.copysign(110, x)
            elif abs_x > 0.65 and abs(offset) < 60:
                offset = self.params["direction_sign"] * math.copysign(60, x)

        return safe_target(offset, limit)
        control_dt = (
            self.params["control_period"]
            if self.last_control_mono is None
            else now - self.last_control_mono
        )
        control_dt = clamp(
            control_dt,
            0.0,
            self.params["control_period"] * 2.0,
        )

        abs_x = abs(x)
        abs_vx = abs(vx)
        tolerance = self.params["center_tolerance"]
        max_offset = min(self.params["max_motor_offset"], CENTER_PULSE_MAX_STEPS)
        brake_limit = min(
            self.params["absolute_motor_limit"],
            max(self.params["max_motor_offset"], CENTER_BRAKE_LIMIT_STEPS),
        )

        def target_from_offset(offset, limit=None):
            limit = max_offset if limit is None else limit
            offset = clamp(round_away_from_zero(offset), -limit, limit)
            return level + offset

        def start_pulse(magnitude):
            self.center_sm_state = "pulse"
            self.center_sm_started_mono = now
            self.center_sm_motion_dir = -1 if x > 0.0 else 1
            self.center_sm_dir = self.params["direction_sign"] * self.center_sm_motion_dir
            self.center_sm_base_x = x
            self.center_sm_magnitude = int(clamp(magnitude, CENTER_PULSE_FIRST_STEPS, max_offset))
            self.integral_error = 0.0
            self.previous_control_error = None
            return target_from_offset(self.center_sm_dir * self.center_sm_magnitude)

        predicted_x = clamp(
            x + vx * self.params["center_brake_lookahead"],
            -CENTER_PREDICT_MAX_CM,
            CENTER_PREDICT_MAX_CM,
        )
        predicted_abs_x = abs(predicted_x)

        if abs_x <= tolerance and abs_vx <= CENTER_HOLD_SPEED_CM_S:
            self.center_sm_state = "idle"
            self.center_sm_started_mono = None
            self.integral_error *= 0.2
            self.previous_control_error = None
            return level

        if abs_x >= CENTER_FAST_BRAKE_ENTRY_CM and abs_vx >= CENTER_FAST_BRAKE_SPEED_CM_S:
            self.center_sm_state = "damp"
            self.center_sm_started_mono = now
            return target_from_offset(
                self.params["direction_sign"] * math.copysign(brake_limit, vx),
                brake_limit,
            )

        if self.center_sm_state == "pulse" and self.center_sm_started_mono is not None:
            elapsed = now - self.center_sm_started_mono
            move_to_center = (x - self.center_sm_base_x) * self.center_sm_motion_dir
            speed_to_center = vx * self.center_sm_motion_dir
            released = (
                elapsed >= CENTER_PULSE_MIN_S
                and (
                    move_to_center >= CENTER_PULSE_RELEASE_MOVE_CM
                    or speed_to_center >= CENTER_PULSE_RELEASE_SPEED_CM_S
                    or abs_x <= tolerance
                )
            )
            if released:
                self.center_sm_state = "brake"
                self.center_sm_started_mono = now
                return target_from_offset(
                    -self.center_sm_dir * min(CENTER_BRAKE_STEPS, brake_limit),
                    brake_limit,
                )
            if elapsed >= CENTER_PULSE_MAX_S:
                self.center_sm_state = "observe"
                self.center_sm_started_mono = now
                return level
            return target_from_offset(self.center_sm_dir * self.center_sm_magnitude)

        if self.center_sm_state == "observe" and self.center_sm_started_mono is not None:
            elapsed = now - self.center_sm_started_mono
            move_to_center = (x - self.center_sm_base_x) * self.center_sm_motion_dir
            if move_to_center >= CENTER_PULSE_RELEASE_MOVE_CM or abs_x <= tolerance:
                self.center_sm_state = "brake"
                self.center_sm_started_mono = now
                return target_from_offset(
                    -self.center_sm_dir * min(CENTER_BRAKE_STEPS, brake_limit),
                    brake_limit,
                )
            if elapsed < CENTER_PULSE_OBSERVE_S:
                return level
            return start_pulse(self.center_sm_magnitude + CENTER_PULSE_INCREMENT_STEPS)

        if self.center_sm_state == "brake" and self.center_sm_started_mono is not None:
            elapsed = now - self.center_sm_started_mono
            if elapsed < CENTER_BRAKE_S and vx * self.center_sm_motion_dir > -CENTER_DAMP_SPEED_CM_S:
                return target_from_offset(
                    -self.center_sm_dir * min(CENTER_BRAKE_STEPS, brake_limit),
                    brake_limit,
                )
            self.center_sm_state = "damp"
            self.center_sm_started_mono = now

        if self.center_sm_state == "damp":
            if abs_x <= tolerance and abs_vx <= CENTER_HOLD_SPEED_CM_S:
                self.center_sm_state = "idle"
                self.center_sm_started_mono = None
                return level
            if abs_vx >= CENTER_DAMP_SPEED_CM_S:
                return target_from_offset(
                    self.params["direction_sign"]
                    * math.copysign(CENTER_DAMP_STEPS, -vx)
                )
            self.center_sm_state = "idle"
            self.center_sm_started_mono = None

        if abs_x >= CENTER_STUCK_ENTRY_CM and abs_vx <= CENTER_STUCK_SPEED_CM_S:
            if abs_x >= CENTER_DYNAMIC_CM:
                magnitude = CENTER_PULSE_MAX_STEPS
            elif abs_x >= CENTER_CORE_CM:
                magnitude = CENTER_PULSE_FIRST_STEPS + CENTER_PULSE_INCREMENT_STEPS
            else:
                magnitude = CENTER_PULSE_FIRST_STEPS
            return start_pulse(magnitude)

        if predicted_abs_x <= CENTER_CORE_CM:
            offset = self.params["direction_sign"] * (
                CENTER_FINE_KX * predicted_x + CENTER_FINE_KV * vx
            )
            limit = min(max_offset, 320)
        else:
            offset = self.params["direction_sign"] * (
                CENTER_COARSE_KX * predicted_x + CENTER_COARSE_KV * vx
            )
            limit = min(max_offset, 520)
        return target_from_offset(clamp(offset, -limit, limit))

        abs_x = abs(x)
        if abs_x >= EDGE_ESCAPE_ENTER_CM:
            escape_dir = -1 if x > 0.0 else 1
            moving_to_center = x * vx < -EDGE_ESCAPE_CENTER_VX_CM_S
            if self.edge_unstick_dir != escape_dir or self.edge_unstick_started_mono is None:
                self.edge_unstick_dir = escape_dir
                self.edge_unstick_best = abs_x
                self.edge_unstick_timer = 0.0
                self.edge_unstick_started_mono = now
                self.edge_unstick_magnitude = EDGE_ESCAPE_FIRST_STEPS
                self.edge_unstick_last_x = x
                self.integral_error = 0.0
                self.previous_control_error = None

            elapsed = now - self.edge_unstick_started_mono
            if moving_to_center:
                return level
            if elapsed <= EDGE_ESCAPE_PULSE_S:
                offset = self.edge_unstick_dir * min(
                    self.params["max_motor_offset"],
                    self.edge_unstick_magnitude,
                )
                return level + offset
            if elapsed <= EDGE_ESCAPE_PULSE_S + EDGE_ESCAPE_OBSERVE_S:
                return level

            if self.edge_unstick_best is None or abs_x >= self.edge_unstick_best - 0.12:
                self.edge_unstick_magnitude = min(
                    self.edge_unstick_magnitude + EDGE_ESCAPE_STEP_INCREMENT,
                    EDGE_ESCAPE_MAX_STEPS,
                )
            self.edge_unstick_best = abs_x
            self.edge_unstick_last_x = x
            self.edge_unstick_started_mono = now
            return level

        if abs_x < EDGE_ESCAPE_EXIT_CM or abs(vx) > 5.0:
            self.edge_unstick_dir = None
            self.edge_unstick_best = None
            self.edge_unstick_timer = 0.0
            self.edge_unstick_started_mono = None
            self.edge_unstick_magnitude = EDGE_ESCAPE_FIRST_STEPS
            self.edge_unstick_last_x = None

        predicted_x = clamp(
            x + vx * self.params["center_brake_lookahead"],
            -CENTER_PREDICT_MAX_CM,
            CENTER_PREDICT_MAX_CM,
        )

        if False:
            self.center_control_stage = "coarse"
            self.integral_error = 0.0
            self.previous_control_error = None
            self.log(
                f"小球滑出中心微调区 x={x:+.2f} cm，重新启动粗回中。"
            )
            self.write_row(
                "control_event",
                note="ball left fine-control range; coarse centering restarted",
            )

        reached_center = False
        if False and reached_center:
            self.center_control_stage = "fine"
            self.integral_error = 0.0
            self.previous_control_error = None
            self.log(
                f"小球已进入 ±{CENTER_FINE_ENTRY_CM:.1f} cm，"
                "切换为独立 PID 微调。"
            )
            self.write_row("control_event", note="center coarse stage completed; fine control started")

        error = -predicted_x
        steady_error = -x
        if (
            self.previous_control_error is not None
            and error * self.previous_control_error < 0.0
        ):
            self.integral_error *= 0.10
        if abs(vx) <= CENTER_INTEGRATE_MAX_SPEED_CM_S and abs(predicted_x) <= 3.0:
            self.integral_error += steady_error * control_dt
        else:
            self.integral_error *= 0.20
        self.integral_error = clamp(
            self.integral_error,
            -self.params["integral_limit"],
            self.params["integral_limit"],
        )
        self.previous_control_error = error

        target = compute_center_pid_target(
            x=predicted_x,
            vx=vx,
            integral_error=self.integral_error,
            neutral_position=level,
            direction_sign=self.params["direction_sign"],
            max_offset_steps=self.params["max_motor_offset"],
            kp=self.params["kp"],
            ki=self.params["ki"],
            kd=self.params["kd"],
        )
        if abs(vx) > 16.0 and abs_x < 5.0:
            target = level + (-1 if vx > 0.0 else 1) * min(self.params["max_motor_offset"], 650)
        elif abs(vx) > 10.0 and abs_x < 3.0:
            target = level + (-1 if vx > 0.0 else 1) * min(self.params["max_motor_offset"], 500)
        return target

    def send_neutral_target(self):
        if self.neutral_motor_position is None:
            return
        self.controller_motor_target = self.neutral_motor_position
        if self.last_sent_motor_target != self.neutral_motor_position:
            if self.send_motor(f"GOTO {self.neutral_motor_position}"):
                self.last_sent_motor_target = self.neutral_motor_position

    def prepare_provisional_neutral(self):
        old_neutral = self.neutral_motor_position
        self.neutral_motor_position = self.motor_status.current
        self.controller_motor_target = self.motor_status.current
        self.last_sent_motor_target = self.motor_status.target
        self.integral_error = 0.0
        self.previous_control_error = None
        self.last_control_mono = None
        self.log(
            f"捕获当前电机位置为本轮中性位置："
            f"{old_neutral} -> {self.neutral_motor_position} 步。"
        )
        return
        if self.neutral_motor_position is not None:
            return
        self.neutral_motor_position = self.motor_status.current
        self.controller_motor_target = self.motor_status.current
        self.last_sent_motor_target = self.motor_status.target
        self.log(f"使用启动中性位置 {self.neutral_motor_position} 步继续搜索。")

    def motor_command_limits(self, *, center_control_phase=False):
        reference = self.neutral_motor_position
        startup_low = reference - self.params["absolute_motor_limit"]
        startup_high = reference + self.params["absolute_motor_limit"]
        offset_limit = self.params["max_motor_offset"]
        if center_control_phase:
            offset_limit = max(offset_limit, CENTER_BRAKE_LIMIT_STEPS)
        return (
            max(
                startup_low,
                self.neutral_motor_position - offset_limit,
            ),
            min(
                startup_high,
                self.neutral_motor_position + offset_limit,
            ),
        )

    def update_center_training(self, now):
        if self.phase == "training_perturb":
            target_error = self.target_x - self.x_filtered
            crossed_target = (
                self.training_direction * (self.x_filtered - self.target_x) >= 0.0
            )
            settled_at_target = (
                abs(target_error) <= TRAINING_PERTURB_TOLERANCE_CM
                and abs(self.vx_filtered) <= TRAINING_PERTURB_MAX_SPEED_CM_S
            )
            if crossed_target or settled_at_target:
                self.training_return_started_mono = now
                self.training_result_recorded = False
                self.set_phase("training_center", 0.0, "disturbance reached; returning to center")
                self.log(
                    f"回中训练第 {self.episode_id} 轮：从 x={self.x_filtered:+.2f} cm 开始回中。"
                )
            elif now - self.phase_started_mono > TRAINING_PERTURB_TIMEOUT_S:
                self.enter_pause("PD disturbance could not reach target")

        elif self.phase == "training_center":
            elapsed = now - self.training_return_started_mono
            if self.phase_is_stable(now, self.params["center_tolerance"], self.params["hold_time"], 0.8):
                if not self.training_result_recorded:
                    success = elapsed <= 5.0
                    self.record_center_training_result(success, elapsed)
                self.send_neutral_target()
                if self.params["episode_limit"] > 0 and self.completed_episodes >= self.params["episode_limit"]:
                    self.mode = "monitor"
                    self.set_phase("monitor", 0.0, "center training completed")
                    self.log("回中训练轮数已经完成。")
                else:
                    self.set_phase("training_wait", 0.0, "waiting before next disturbance")
            elif elapsed > 5.0 and not self.training_result_recorded:
                self.record_center_training_result(False, elapsed)
            elif elapsed > 20.0:
                self.enter_pause("center training return timed out")

        elif self.phase == "training_wait" and now - self.phase_started_mono >= 0.8:
            self.episode_id += 1
            self.training_return_started_mono = None
            self.training_result_recorded = False
            self.begin_random_training_perturb("starting next random disturbance")

    def record_center_training_result(self, success, elapsed):
        self.training_result_recorded = True
        self.completed_episodes += 1
        if success:
            self.successful_episodes += 1
        else:
            self.failed_episodes += 1
        self.write_row(
            "episode_result",
            success=int(success),
            note=f"center return {'success' if success else 'failed'} in {elapsed:.3f}s",
        )
        self.log(
            f"回中训练第 {self.episode_id} 轮{'成功' if success else '超时'}：{elapsed:.3f} 秒。"
        )

    def retry_centering_or_pause(self, reason):
        if (
            self.center_retry_count < 3
            and self.x_filtered is not None
            and abs(self.x_filtered) < self.params["soft_x_limit"]
            and self.startup_motor_position is not None
            and abs(self.motor_status.current - self.startup_motor_position)
            < self.params["absolute_motor_limit"]
        ):
            self.center_retry_count += 1
            self.integral_error = 0.0
            self.previous_control_error = None
            self.last_control_mono = None
            self.last_control_vision_sequence = -1
            self.phase_started_mono = time.perf_counter()
            self.stable_since_mono = None
            self.write_row(
                "phase_event",
                note=f"centering retry {self.center_retry_count}: {reason}",
            )
            self.log(
                f"归中自动重试 {self.center_retry_count}/3：保持中性位置 "
                f"{self.neutral_motor_position} 步。"
            )
            return
        self.enter_pause(reason)

    def poll_motor(self, now):
        if not self.connected:
            return
        if self.last_pos_poll_mono is None or now - self.last_pos_poll_mono >= 0.25:
            self.send_motor("POS?", record=False)
            self.last_pos_poll_mono = now

    def write_row(self, row_type, *, command="", success="", note=""):
        if not self.csv_writer or self.start_mono is None:
            return
        now_mono = time.perf_counter()
        now_wall = time.time()
        vision_age = None
        if self.last_valid_vision_mono is not None:
            vision_age = now_mono - self.last_valid_vision_mono
        task_elapsed = None
        if self.task_started_mono is not None:
            task_elapsed = now_mono - self.task_started_mono
        error = None
        if self.x_filtered is not None:
            error = self.target_x - self.x_filtered
        row = {
            "wall_time_s": self.fmt(now_wall),
            "relative_time_s": self.fmt(now_mono - self.start_mono),
            "row_type": row_type,
            "episode_id": self.episode_id,
            "phase": self.phase,
            "target_x_cm": self.fmt(self.target_x),
            "x_raw_cm": self.fmt(self.x_raw),
            "x_filtered_cm": self.fmt(self.x_filtered),
            "vx_filtered_cm_s": self.fmt(self.vx_filtered),
            "error_cm": self.fmt(error),
            "integral_error_cm_s": self.fmt(self.integral_error),
            "vision_source_time_s": self.fmt(self.last_vision_source_time),
            "vision_rx_time_s": self.fmt(
                None if self.last_valid_vision_mono is None else self.last_valid_vision_mono - self.start_mono
            ),
            "vision_age_s": self.fmt(vision_age),
            "command": command,
            "controller_motor_target": self.fmt(self.controller_motor_target),
            "neutral_motor_position": self.fmt(self.neutral_motor_position),
            "motor_current": self.motor_status.current,
            "motor_target": self.motor_status.target,
            "motor_moving": self.motor_status.moving,
            "motor_speed": self.motor_status.speed,
            "task_elapsed_s": self.fmt(task_elapsed),
            "success": success,
            "note": note,
        }
        self.csv_writer.writerow(row)

    def update_status(self):
        x_text = "--" if self.x_filtered is None else f"{self.x_filtered:+.3f} cm"
        vx_text = "--" if self.x_filtered is None else f"{self.vx_filtered:+.3f} cm/s"
        self.x_label.configure(text=f"x: {x_text}")
        self.vx_label.configure(text=f"vx: {vx_text}")
        self.target_label.configure(text=f"target: {self.target_x:+.1f} cm")
        self.phase_label.configure(text=f"phase: {self.phase}")
        self.motor_label.configure(
            text=(
                f"motor: current={self.motor_status.current}, target={self.motor_status.target}, "
                f"controller={self.controller_motor_target}, neutral={self.neutral_motor_position}"
            )
        )
        self.episode_label.configure(text=f"episode: {self.episode_id} / done {self.completed_episodes}")
        self.result_label.configure(
            text=f"success/fail: {self.successful_episodes}/{self.failed_episodes}"
        )

    def draw_plot(self):
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 10)
        height = max(canvas.winfo_height(), 10)
        pad_left = 46
        pad_right = 16
        pad_y = 30
        canvas.create_rectangle(0, 0, width, height, fill="#111827", outline="")
        for value in (-10, -5, 0, 5, 10):
            py = pad_y + (10 - value) / 20 * (height - 2 * pad_y)
            color = "#4b5563" if value == 0 else "#263244"
            canvas.create_line(pad_left, py, width - pad_right, py, fill=color)
            canvas.create_text(8, py, text=f"{value:+d}", fill="#9ca3af", anchor="w")

        if len(self.plot_points) < 2:
            canvas.create_text(width // 2, height // 2, text="等待视觉数据", fill="#9ca3af")
            return

        points = list(self.plot_points)
        latest_t = points[-1][0]
        earliest_t = max(points[0][0], latest_t - 30.0)
        points = [item for item in points if item[0] >= earliest_t]
        time_span = max(latest_t - earliest_t, 1.0)

        x_line = []
        target_line = []
        for timestamp, x, target in points:
            px = pad_left + (timestamp - earliest_t) / time_span * (width - pad_left - pad_right)
            x_py = pad_y + (10 - clamp(x, -10, 10)) / 20 * (height - 2 * pad_y)
            target_py = pad_y + (10 - clamp(target, -10, 10)) / 20 * (height - 2 * pad_y)
            x_line.extend((px, x_py))
            target_line.extend((px, target_py))
        if len(target_line) >= 4:
            canvas.create_line(*target_line, fill="#f59e0b", width=2, dash=(6, 4))
            canvas.create_line(*x_line, fill="#22c55e", width=2)
        canvas.create_text(pad_left, height - 10, text=f"{earliest_t:.1f}s", fill="#9ca3af", anchor="w")
        canvas.create_text(width - pad_right, height - 10, text=f"{latest_t:.1f}s", fill="#9ca3af", anchor="e")
        canvas.create_text(width - 160, 14, text="绿色: 小球  黄色: 目标", fill="#d1d5db")

    def _tick(self):
        if self.connected:
            self.process_queues()
            now = time.perf_counter()
            if self.mode in ("centering", "auto", "center_training"):
                vision_stale = (
                    self.last_valid_vision_mono is None
                    or now - self.last_valid_vision_mono > self.params["max_vision_age"]
                )
                if self.phase == "vision_recovery":
                    self.update_vision_recovery(now)
                elif vision_stale:
                    self.start_vision_recovery(now)
                else:
                    self.update_state_machine(now)
                    self.update_controller(now)
            self.poll_motor(now)
            self.update_status()
            self.draw_plot()
            if self.csv_file and (self.last_flush_mono is None or now - self.last_flush_mono >= 0.5):
                self.csv_file.flush()
                self.last_flush_mono = now
        self.after(25, self._tick)

    def log(self, text):
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.insert("end", f"[{timestamp}] {text}\n")
        self.log_text.see("end")

    def on_close(self):
        if self.connected:
            self.disconnect_ports()
        self.destroy()

    @staticmethod
    def fmt(value):
        if value is None:
            return ""
        if isinstance(value, float):
            return f"{value:.6f}"
        return value


def run_self_test():
    cases = [
        (0.0, 8.0, 0.0, -4),
        (5.0, 0.0, 0.0, 2),
        (-5.0, 0.0, 0.0, -2),
        (5.0, 5.0, 0.0, 0),
        (0.0, 8.0, -20.0, -2),
    ]
    for target_x, x, vx, expected in cases:
        actual = compute_pid_motor_target(
            target_x=target_x,
            x=x,
            vx=vx,
            neutral_position=0,
            kff=0.0,
            kp=0.45,
            ki=0.12,
            kd=0.08,
            integral_error=0.0,
            direction_sign=1,
            max_offset_steps=5,
        )
        if actual != expected:
            raise AssertionError(
                f"PD case failed: target={target_x}, x={x}, vx={vx}, expected={expected}, actual={actual}"
            )
    integral_case = compute_pid_motor_target(
        target_x=0.0,
        x=4.6,
        vx=0.0,
        neutral_position=0,
        kff=0.0,
        kp=0.45,
        ki=0.12,
        kd=0.08,
        integral_error=-10.0,
        direction_sign=1,
        max_offset_steps=5,
    )
    if integral_case != -3:
        raise AssertionError(f"PID integral case failed: expected -3, actual={integral_case}")
    feedforward_case = compute_pid_motor_target(
        target_x=5.0,
        x=0.0,
        vx=0.0,
        neutral_position=-6,
        kff=0.7,
        kp=0.45,
        ki=0.15,
        kd=0.08,
        integral_error=0.0,
        direction_sign=1,
        max_offset_steps=6,
    )
    if feedforward_case != 0:
        raise AssertionError(f"PID feedforward case failed: expected 0, actual={feedforward_case}")

    brake_cases = [
        (4.0, -0.2, 5.0, True),
        (5.1, 0.4, 5.0, True),
        (4.0, 1.0, 5.0, False),
        (-4.0, 0.2, -5.0, True),
        (-5.1, -0.4, -5.0, True),
        (-4.0, -1.0, -5.0, False),
    ]
    for x, vx, target_x, expected in brake_cases:
        actual = brake_phase_complete(x, vx, target_x, tolerance=0.8)
        if actual != expected:
            raise AssertionError(
                f"brake phase case failed: x={x}, vx={vx}, target={target_x}, "
                f"expected={expected}, actual={actual}"
            )

    center_pid_cases = [
        (-3.0, -4.8, 0.0, 100),
        (-1.6, 6.0, 0.0, 58),
        (2.0, 0.0, 0.0, -100),
        (-2.6, 0.0, 1.5, 100),
        (-2.55, 0.0, 14.0, 100),
    ]
    for x, vx, integral_error, expected in center_pid_cases:
        actual = compute_center_pid_target(
            x=x,
            vx=vx,
            integral_error=integral_error,
            neutral_position=0,
            direction_sign=1,
            max_offset_steps=100,
        )
        if actual != expected:
            raise AssertionError(
                f"center PID case failed: x={x}, vx={vx}, "
                f"integral={integral_error}, expected={expected}, actual={actual}"
            )

    perturb_cases = [
        (2.0, 0.0, 0.0, 28),
        (-2.0, 0.0, 0.0, -28),
        (2.0, 1.8, 2.0, -4),
        (-2.0, -1.8, -2.0, 4),
    ]
    for target_x, x, vx, expected in perturb_cases:
        actual = compute_training_perturb_target(
            target_x=target_x,
            x=x,
            vx=vx,
            neutral_position=0,
            direction_sign=1,
            max_offset_steps=100,
        )
        if actual != expected:
            raise AssertionError(
                f"training PD case failed: target={target_x}, x={x}, vx={vx}, "
                f"expected={expected}, actual={actual}"
            )

    rng = random.Random(20260731)
    random_targets = [choose_random_training_target(0.0, rng) for _ in range(100)]
    if not all(
        TRAINING_PERTURB_TARGET_MIN_CM <= abs(target) <= TRAINING_PERTURB_TARGET_MAX_CM
        for target in random_targets
    ):
        raise AssertionError("random disturbance target escaped configured range")
    if not any(target > 0 for target in random_targets) or not any(
        target < 0 for target in random_targets
    ):
        raise AssertionError("random disturbance targets did not cover both directions")
    print("auto_balance_gui self-test passed")


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        run_self_test()
    else:
        forced_neutral = None
        if "--neutral-position" in sys.argv:
            index = sys.argv.index("--neutral-position")
            if index + 1 >= len(sys.argv):
                raise SystemExit("--neutral-position requires an integer")
            forced_neutral = int(sys.argv[index + 1])
        app = AutoBalanceApp(forced_neutral_position=forced_neutral)
        if "--auto-connect" in sys.argv:
            app.after(400, app.connect_ports)
        if "--auto-center" in sys.argv:
            app.after(1800, app.wait_for_auto_start, "start_centering")
        if "--auto-task" in sys.argv:
            app.episode_limit_var.set("1")
            app.after(1800, app.wait_for_auto_start, "start_auto_task")
        if "--center-training" in sys.argv:
            app.episode_limit_var.set("6")
            app.after(1800, app.wait_for_auto_start, "start_center_training")
        app.mainloop()
