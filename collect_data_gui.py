import csv
import queue
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

from collect_data import MotorStatus, VisionState, parse_motor_status, parse_vision_line


CSV_FIELDS = [
    "wall_time_s",
    "relative_time_s",
    "row_type",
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
    "action_steps",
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


class DataCollectorApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Ball Balance Data Collector")
        self.geometry("1120x720")
        self.minsize(960, 640)

        self.motor_port = None
        self.vision_port = None
        self.stop_event = threading.Event()
        self.motor_queue = queue.Queue()
        self.vision_queue = queue.Queue()

        self.motor_status = MotorStatus()
        self.vision_state = VisionState()
        self.last_x = None
        self.last_x_mono = None
        self.rejected_vision_count = 0
        self.boundary_over_count = 0

        self.csv_file = None
        self.csv_writer = None
        self.start_wall = None
        self.start_mono = None
        self.next_sample_elapsed = 0.0
        self.last_sample_elapsed = None
        self.sample_index = 0

        self.running = False
        self.manual_state = "idle"
        self.manual_round_index = 0
        self.current_action = 0
        self.commanded_position = 0
        self.command = ""
        self.command_sent_mono = None
        self.phase = "idle"
        self.return_after_id = None

        self.plot_points = []

        self._build_ui()
        self.refresh_ports()
        self.after(30, self._tick)

    def _build_ui(self):
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        left = ttk.Frame(self, padding=10)
        left.grid(row=0, column=0, sticky="ns")
        right = ttk.Frame(self, padding=(0, 10, 10, 10))
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)

        ttk.Label(left, text="串口").grid(row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(left, text="电机 STM32").grid(row=1, column=0, sticky="w", pady=(8, 2))
        self.motor_combo = ttk.Combobox(left, width=24, state="readonly")
        self.motor_combo.grid(row=1, column=1, sticky="ew", pady=(8, 2))

        ttk.Label(left, text="视觉 Maix").grid(row=2, column=0, sticky="w", pady=2)
        self.vision_combo = ttk.Combobox(left, width=24, state="readonly")
        self.vision_combo.grid(row=2, column=1, sticky="ew", pady=2)

        ttk.Button(left, text="刷新 COM", command=self.refresh_ports).grid(row=3, column=0, columnspan=2, sticky="ew", pady=(6, 12))

        ttk.Label(left, text="参数").grid(row=4, column=0, columnspan=2, sticky="w")
        self.motor_baud_var = tk.StringVar(value="115200")
        self.vision_baud_var = tk.StringVar(value="115200")
        self.speed_var = tk.StringVar(value="200")
        self.round_actions_var = tk.StringVar(value="-5,5,-10,10,-15,15")
        self.record_time_var = tk.StringVar(value="2.0")
        self.return_time_var = tk.StringVar(value="1.0")
        self.sample_period_var = tk.StringVar(value="0.0333")
        self.max_vision_age_var = tk.StringVar(value="0.15")
        self.x_limit_var = tk.StringVar(value="11")
        self.max_x_jump_var = tk.StringVar(value="4.0")
        self.boundary_frames_var = tk.StringVar(value="3")
        self.stop_on_exit_var = tk.BooleanVar(value=True)
        self.zero_on_start_var = tk.BooleanVar(value=False)

        row = 5
        for label, var in [
            ("电机波特率", self.motor_baud_var),
            ("视觉波特率", self.vision_baud_var),
            ("电机速度", self.speed_var),
            ("轮次动作", self.round_actions_var),
            ("记录秒数", self.record_time_var),
            ("回退等待", self.return_time_var),
            ("采样周期", self.sample_period_var),
            ("视觉最大年龄", self.max_vision_age_var),
            ("X 安全边界", self.x_limit_var),
        ]:
            ttk.Label(left, text=label).grid(row=row, column=0, sticky="w", pady=2)
            ttk.Entry(left, textvariable=var, width=18).grid(row=row, column=1, sticky="ew", pady=2)
            row += 1

        ttk.Checkbutton(left, text="启动时发送 ZERO", variable=self.zero_on_start_var).grid(row=row, column=0, columnspan=2, sticky="w", pady=(6, 2))
        row += 1
        ttk.Checkbutton(left, text="停止时发送 STOP", variable=self.stop_on_exit_var).grid(row=row, column=0, columnspan=2, sticky="w", pady=2)
        row += 1

        ttk.Label(left, text="输出 CSV").grid(row=row, column=0, columnspan=2, sticky="w", pady=(12, 2))
        row += 1
        ttk.Label(left, text="X max jump").grid(row=row, column=0, sticky="w", pady=2)
        ttk.Entry(left, textvariable=self.max_x_jump_var, width=18).grid(row=row, column=1, sticky="ew", pady=2)
        row += 1
        ttk.Label(left, text="Boundary frames").grid(row=row, column=0, sticky="w", pady=2)
        ttk.Entry(left, textvariable=self.boundary_frames_var, width=18).grid(row=row, column=1, sticky="ew", pady=2)
        row += 1

        self.output_var = tk.StringVar(value=str(Path("data") / time.strftime("ball_gui_%Y%m%d_%H%M%S.csv")))
        ttk.Entry(left, textvariable=self.output_var, width=32).grid(row=row, column=0, columnspan=2, sticky="ew")
        row += 1
        ttk.Button(left, text="选择文件", command=self.choose_output).grid(row=row, column=0, columnspan=2, sticky="ew", pady=(4, 12))
        row += 1

        self.start_btn = ttk.Button(left, text="开始采集", command=self.start_collection)
        self.start_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        self.next_btn = ttk.Button(left, text="开始下一轮", command=self.start_next_round, state="disabled")
        self.next_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)
        row += 1
        self.stop_btn = ttk.Button(left, text="停止采集", command=self.stop_collection, state="disabled")
        self.stop_btn.grid(row=row, column=0, columnspan=2, sticky="ew", pady=2)

        status = ttk.LabelFrame(right, text="实时状态", padding=8)
        status.grid(row=0, column=0, sticky="ew")
        for col in range(6):
            status.columnconfigure(col, weight=1)

        self.x_label = ttk.Label(status, text="x: --")
        self.x_label.grid(row=0, column=0, sticky="w")
        self.vx_label = ttk.Label(status, text="raw_vx: --")
        self.vx_label.grid(row=0, column=1, sticky="w")
        self.round_label = ttk.Label(status, text="round: 0")
        self.round_label.grid(row=0, column=2, sticky="w")
        self.phase_label = ttk.Label(status, text="phase: idle")
        self.phase_label.grid(row=0, column=3, sticky="w")
        self.motor_label = ttk.Label(status, text="motor: --")
        self.motor_label.grid(row=0, column=4, sticky="w")
        self.file_label = ttk.Label(status, text="file: --")
        self.file_label.grid(row=0, column=5, sticky="w")

        self.canvas = tk.Canvas(right, bg="#111827", height=320, highlightthickness=0)
        self.canvas.grid(row=1, column=0, sticky="nsew", pady=(10, 10))
        self.canvas.bind("<Configure>", lambda _event: self.draw_plot())

        log_frame = ttk.LabelFrame(right, text="日志", padding=6)
        log_frame.grid(row=2, column=0, sticky="nsew")
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, height=10, wrap="word")
        self.log_text.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(log_frame, command=self.log_text.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=scroll.set)

    def refresh_ports(self):
        if list_ports is None:
            messagebox.showerror("缺少依赖", "请先安装 pyserial: pip install pyserial")
            return
        ports = [p.device for p in list_ports.comports()]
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
            title="保存 CSV",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            initialfile=Path(self.output_var.get()).name,
        )
        if path:
            self.output_var.set(path)

    def log(self, text):
        ts = time.strftime("%H:%M:%S")
        self.log_text.insert("end", f"[{ts}] {text}\n")
        self.log_text.see("end")

    def parse_actions(self):
        actions = []
        for part in self.round_actions_var.get().split(","):
            part = part.strip()
            if part:
                actions.append(int(part))
        if not actions:
            raise ValueError("轮次动作不能为空")
        return actions

    def start_collection(self):
        if serial is None:
            messagebox.showerror("缺少依赖", "请先安装 pyserial: pip install pyserial")
            return
        if not self.motor_combo.get() or not self.vision_combo.get():
            messagebox.showwarning("串口未选择", "请选择电机串口和视觉串口")
            return

        try:
            self.round_actions = self.parse_actions()
            self.record_time_s = float(self.record_time_var.get())
            self.return_time_s = float(self.return_time_var.get())
            self.sample_period_s = float(self.sample_period_var.get())
            self.max_vision_age_s = float(self.max_vision_age_var.get())
            self.x_limit = None if not self.x_limit_var.get().strip() else float(self.x_limit_var.get())
            self.max_x_jump = None if not self.max_x_jump_var.get().strip() else float(self.max_x_jump_var.get())
            self.boundary_frames = max(1, int(self.boundary_frames_var.get()))
            speed = int(self.speed_var.get())
            motor_baud = int(self.motor_baud_var.get())
            vision_baud = int(self.vision_baud_var.get())
        except ValueError as exc:
            messagebox.showerror("参数错误", str(exc))
            return

        try:
            self.motor_port = open_serial_port(self.motor_combo.get(), motor_baud)
            self.vision_port = open_serial_port(self.vision_combo.get(), vision_baud)
        except Exception as exc:
            messagebox.showerror("串口打开失败", str(exc))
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
        self.vision_state = VisionState()
        self.last_x = None
        self.last_x_mono = None
        self.rejected_vision_count = 0
        self.boundary_over_count = 0
        self.sample_index = 0
        self.next_sample_elapsed = 0.0
        self.last_sample_elapsed = None
        self.manual_round_index = 0
        self.current_action = 0
        self.commanded_position = 0
        self.command = ""
        self.command_sent_mono = None
        self.phase = "manual_wait_user"
        self.manual_state = "wait_user"
        self.plot_points = []
        self.start_wall = time.time()
        self.start_mono = time.perf_counter()

        threading.Thread(target=self.serial_reader, args=(self.motor_port, self.motor_queue, "motor"), daemon=True).start()
        threading.Thread(target=self.serial_reader, args=(self.vision_port, self.vision_queue, "vision"), daemon=True).start()

        self.running = True
        self.start_btn.configure(state="disabled")
        self.next_btn.configure(state="normal")
        self.stop_btn.configure(state="normal")
        self.file_label.configure(text=f"file: {out_path.name}")

        self.send_motor(f"SPEED {speed}")
        if self.zero_on_start_var.get():
            self.send_motor("ZERO")

        self.write_row("start", note="GUI manual rounds collection started")
        self.log("采集已开始。把小球放中间后，点击“开始下一轮”。")

    def stop_collection(self):
        if not self.running:
            return
        self.write_row("stop", note="collection stopped")
        if self.stop_on_exit_var.get():
            self.send_motor("STOP")

        self.stop_event.set()
        self.running = False
        self.manual_state = "idle"
        if self.return_after_id is not None:
            self.after_cancel(self.return_after_id)
            self.return_after_id = None

        for port in (self.motor_port, self.vision_port):
            try:
                if port:
                    port.close()
            except Exception:
                pass

        if self.csv_file:
            self.csv_file.flush()
            self.csv_file.close()
        self.csv_file = None
        self.csv_writer = None

        self.start_btn.configure(state="normal")
        self.next_btn.configure(state="disabled")
        self.stop_btn.configure(state="disabled")
        self.log("采集已停止。")

    def start_next_round(self):
        if not self.running or self.manual_state != "wait_user":
            return

        action = self.round_actions[self.manual_round_index % len(self.round_actions)]
        self.manual_round_index += 1
        self.current_action = action
        self.commanded_position += action
        self.command = f"MOVE {action}"
        self.command_sent_mono = time.perf_counter()
        self.phase = "manual_round_record"
        self.manual_state = "recording"

        self.send_motor(self.command)
        self.write_row("action_event", note="manual round started")
        self.log(f"第 {self.manual_round_index} 轮：发送 {self.command}，记录 {self.record_time_s:.2f}s")
        self.next_btn.configure(state="disabled")
        self.return_after_id = self.after(int(self.record_time_s * 1000), self.return_motor)

    def return_motor(self):
        if not self.running or self.manual_state != "recording":
            return
        return_steps = -self.current_action
        self.commanded_position += return_steps
        self.command = f"MOVE {return_steps}"
        self.current_action = return_steps
        self.command_sent_mono = time.perf_counter()
        self.phase = "manual_round_return"
        self.manual_state = "returning"

        self.send_motor(self.command)
        self.write_row("action_event", note="returning motor to initial position")
        self.log(f"第 {self.manual_round_index} 轮：发送 {self.command} 回初始位置。请把小球放回中间。")
        self.return_after_id = self.after(int(self.return_time_s * 1000), self.ready_for_next_round)

    def ready_for_next_round(self):
        if not self.running:
            return
        self.phase = "manual_wait_user"
        self.manual_state = "wait_user"
        self.current_action = 0
        self.next_btn.configure(state="normal")
        self.write_row("round_ready", note="ready for next manual round")
        self.log("准备下一轮。小球放中间后点击“开始下一轮”。")

    def serial_reader(self, port, out_queue, label):
        while not self.stop_event.is_set():
            try:
                raw = port.readline()
            except Exception as exc:
                out_queue.put((time.time(), time.perf_counter(), f"ERR {label} read failed: {exc}"))
                return
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line:
                out_queue.put((time.time(), time.perf_counter(), line))

    def send_motor(self, command):
        if not self.motor_port:
            return
        try:
            self.motor_port.write((command.strip() + "\n").encode("utf-8"))
            self.motor_port.flush()
        except Exception as exc:
            self.log(f"发送电机命令失败：{exc}")

    def _tick(self):
        if self.running:
            self.process_queues()
            self.write_due_samples()
            self.update_status()
            self.draw_plot()
            if self.csv_file:
                self.csv_file.flush()
        self.after(30, self._tick)

    def process_queues(self):
        while not self.motor_queue.empty():
            rx_wall, rx_mono, line = self.motor_queue.get_nowait()
            parse_motor_status(self.motor_status, line, rx_wall, rx_mono)
            self.write_row("motor_event", now_wall=rx_wall, now_mono=rx_mono, motor_raw=line)

        while not self.vision_queue.empty():
            rx_wall, rx_mono, line = self.vision_queue.get_nowait()
            parsed = parse_vision_line(line)
            if parsed is None:
                continue

            x, source_time = parsed
            if self.x_limit is not None and abs(x) > self.x_limit:
                self.boundary_over_count += 1
                if self.boundary_over_count <= 5 or self.boundary_over_count % 20 == 0:
                    self.log(f"ignore x outside limit: {x:.3f}")
                continue

            if self.max_x_jump is not None and self.last_x is not None and abs(x - self.last_x) > self.max_x_jump:
                self.rejected_vision_count += 1
                self.boundary_over_count = 0
                if self.rejected_vision_count <= 5 or self.rejected_vision_count % 20 == 0:
                    self.log(f"ignore x jump: last={self.last_x:.3f}, raw={x:.3f}")
                continue

            raw_vx = None
            if self.last_x is not None and self.last_x_mono is not None and rx_mono > self.last_x_mono:
                raw_vx = (x - self.last_x) / (rx_mono - self.last_x_mono)
            self.rejected_vision_count = 0
            self.last_x = x
            self.last_x_mono = rx_mono

            self.vision_state.x = x
            self.vision_state.raw_vx = raw_vx
            self.vision_state.source_time = source_time
            self.vision_state.rx_mono = rx_mono
            self.vision_state.rx_wall = rx_wall
            self.vision_state.raw = line
            self.plot_points.append((rx_mono - self.start_mono, x))
            self.plot_points = self.plot_points[-600:]
            self.write_row("vision_event", now_wall=rx_wall, now_mono=rx_mono, vision_raw=line)

            if self.x_limit is not None and abs(x) > self.x_limit:
                self.boundary_over_count += 1
                self.log(f"x boundary suspect {self.boundary_over_count}/{self.boundary_frames}: {x:.3f}")
            else:
                self.boundary_over_count = 0

            if False:
                self.log(f"x 超过安全边界：{x:.3f}")
                self.send_motor("STOP")
                self.write_row("safety_stop", note=f"abs(x)>{self.x_limit}")
                self.stop_collection()
                return

    def write_due_samples(self):
        elapsed = time.perf_counter() - self.start_mono
        while elapsed >= self.next_sample_elapsed:
            scheduled_time = self.next_sample_elapsed
            sample_late = elapsed - scheduled_time
            vision_is_fresh = (
                self.vision_state.x is not None
                and self.vision_state.rx_mono is not None
                and (time.perf_counter() - self.vision_state.rx_mono) <= self.max_vision_age_s
            )
            if not vision_is_fresh:
                self.next_sample_elapsed += self.sample_period_s
                continue

            dt = None if self.last_sample_elapsed is None else scheduled_time - self.last_sample_elapsed
            self.last_sample_elapsed = scheduled_time
            self.sample_index += 1
            self.write_row(
                "sample",
                sample_index=self.sample_index,
                scheduled_time=scheduled_time,
                sample_late=sample_late,
                dt=dt,
            )
            self.next_sample_elapsed += self.sample_period_s

    def write_row(
        self,
        row_type,
        now_wall=None,
        now_mono=None,
        sample_index="",
        scheduled_time=None,
        sample_late=None,
        dt=None,
        vision_raw=None,
        motor_raw=None,
        note="",
    ):
        if not self.csv_writer or self.start_mono is None:
            return

        now_wall = time.time() if now_wall is None else now_wall
        now_mono = time.perf_counter() if now_mono is None else now_mono
        relative = now_mono - self.start_mono
        vision_age = None if self.vision_state.rx_mono is None else now_mono - self.vision_state.rx_mono
        action_age = None if self.command_sent_mono is None else now_mono - self.command_sent_mono
        motor_age = None if self.motor_status.rx_mono is None else now_mono - self.motor_status.rx_mono

        row = {
            "wall_time_s": self.fmt(now_wall),
            "relative_time_s": self.fmt(relative),
            "row_type": row_type,
            "phase": self.phase,
            "episode_id": self.manual_round_index,
            "sample_index": sample_index,
            "scheduled_time_s": self.fmt(scheduled_time),
            "sample_late_s": self.fmt(sample_late),
            "dt_s": self.fmt(dt),
            "x": self.fmt(self.vision_state.x),
            "raw_vx": self.fmt(self.vision_state.raw_vx),
            "vision_source_time_s": self.fmt(self.vision_state.source_time),
            "vision_rx_time_s": self.fmt(None if self.vision_state.rx_mono is None else self.vision_state.rx_mono - self.start_mono),
            "vision_age_s": self.fmt(vision_age),
            "vision_valid": "" if vision_age is None else int(vision_age <= self.max_vision_age_s),
            "command": self.command,
            "action_steps": self.current_action,
            "commanded_position": self.commanded_position,
            "command_sent_time_s": self.fmt(None if self.command_sent_mono is None else self.command_sent_mono - self.start_mono),
            "action_age_s": self.fmt(action_age),
            "motor_current": self.motor_status.current,
            "motor_target": self.motor_status.target,
            "motor_moving": self.motor_status.moving,
            "motor_speed": self.motor_status.speed,
            "motor_rx_time_s": self.fmt(None if self.motor_status.rx_mono is None else self.motor_status.rx_mono - self.start_mono),
            "motor_age_s": self.fmt(motor_age),
            "vision_raw": self.vision_state.raw if vision_raw is None else vision_raw,
            "motor_raw": self.motor_status.raw if motor_raw is None else motor_raw,
            "note": note,
        }
        self.csv_writer.writerow(row)

    @staticmethod
    def fmt(value):
        if value is None:
            return ""
        if isinstance(value, float):
            return f"{value:.6f}"
        return value

    def update_status(self):
        x = "--" if self.vision_state.x is None else f"{self.vision_state.x:.3f}"
        vx = "--" if self.vision_state.raw_vx is None else f"{self.vision_state.raw_vx:.3f}"
        self.x_label.configure(text=f"x: {x}")
        self.vx_label.configure(text=f"raw_vx: {vx}")
        self.round_label.configure(text=f"round: {self.manual_round_index}")
        self.phase_label.configure(text=f"phase: {self.phase}")
        self.motor_label.configure(
            text=f"motor: cur={self.motor_status.current} tgt={self.motor_status.target} moving={self.motor_status.moving}"
        )

    def draw_plot(self):
        canvas = self.canvas
        canvas.delete("all")
        w = max(canvas.winfo_width(), 10)
        h = max(canvas.winfo_height(), 10)
        pad = 34
        canvas.create_rectangle(0, 0, w, h, fill="#111827", outline="")
        canvas.create_line(pad, h // 2, w - 10, h // 2, fill="#374151")
        canvas.create_text(8, 12, text="x", fill="#d1d5db", anchor="w")

        if len(self.plot_points) < 2:
            canvas.create_text(w // 2, h // 2, text="等待视觉数据...", fill="#9ca3af")
            return

        xs = [p[0] for p in self.plot_points]
        ys = [p[1] for p in self.plot_points]
        t0, t1 = xs[0], xs[-1]
        y_min, y_max = min(ys), max(ys)
        if abs(y_max - y_min) < 1e-6:
            y_min -= 1
            y_max += 1
        else:
            margin = (y_max - y_min) * 0.12
            y_min -= margin
            y_max += margin

        points = []
        for t, y in self.plot_points:
            px = pad + (t - t0) / max(t1 - t0, 1e-6) * (w - pad - 12)
            py = h - pad - (y - y_min) / (y_max - y_min) * (h - 2 * pad)
            points.extend([px, py])

        canvas.create_line(*points, fill="#22c55e", width=2)
        canvas.create_text(pad, h - 16, text=f"{t0:.1f}s", fill="#9ca3af", anchor="w")
        canvas.create_text(w - 12, h - 16, text=f"{t1:.1f}s", fill="#9ca3af", anchor="e")
        canvas.create_text(8, pad, text=f"{y_max:.2f}", fill="#9ca3af", anchor="w")
        canvas.create_text(8, h - pad, text=f"{y_min:.2f}", fill="#9ca3af", anchor="w")


if __name__ == "__main__":
    app = DataCollectorApp()
    app.mainloop()
