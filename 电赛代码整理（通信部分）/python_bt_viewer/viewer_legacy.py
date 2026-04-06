from __future__ import annotations

import csv
import math
import queue
import statistics
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, scrolledtext, ttk

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import serial
from serial.tools import list_ports


CSV_FIELDS = [
    "pc_time",
    "robot_id",
    "dev_millis",
    "mode",
    "stage",
    "valid",
    "x",
    "y",
    "z",
    "yaw",
]

PROCESS_LOOP_MS = 120
MAX_MESSAGES_PER_TICK = 80
PLOT_REFRESH_INTERVAL = 0.18
LOG_REFRESH_INTERVAL = 0.30
PENDING_POSITION_TIMEOUT = 0.80
COMMAND_OBSERVE_WINDOW = 1.0
COMMAND_POSITION_EPSILON = 0.03
COMMAND_YAW_EPSILON = 0.12
TRACKED_NAV_COMMANDS = {"3", "4", "5", "6"}
PLOT_STEP_CLAMP_DIST = 0.25
PLOT_MEDIAN_WINDOW = 7
PLOT_SMOOTH_ALPHA = 0.30
ARENA_HALF_WIDTH = 1.10
ARENA_HALF_HEIGHT = 1.10
PLOT_AXIS_HALF_RANGE = 1.20


@dataclass
class Telemetry:
    robot_id: str = ""
    dev_millis: float = float("nan")
    mode: str = ""
    stage: str = ""
    valid: bool = False
    x: float = float("nan")
    y: float = float("nan")
    z: float = float("nan")
    yaw: float = float("nan")


@dataclass
class CommandWatch:
    cmd: str
    queued_clock: float
    sent_clock: float | None = None
    baseline: Telemetry | None = None
    telemetry_count: int = 0
    max_position_delta: float = 0.0
    max_yaw_delta: float = 0.0
    reply_seen: bool = False
    evaluated: bool = False


@dataclass
class DebugFrame:
    dev_millis: int = 0
    mode: str = ""
    stage: str = ""
    filter_state: str = ""
    dist: float = float("nan")
    angle_to_target: float = float("nan")
    yaw_err: float = float("nan")
    raw_x: float = float("nan")
    raw_y: float = float("nan")
    flt_x: float = float("nan")
    flt_y: float = float("nan")


class SerialWorker(threading.Thread):
    def __init__(
        self,
        serial_obj: serial.Serial,
        output_queue: queue.Queue[tuple[str, str]],
        tx_queue: queue.Queue[str],
    ) -> None:
        super().__init__(daemon=True)
        self.serial_obj = serial_obj
        self.output_queue = output_queue
        self.tx_queue = tx_queue
        self.stop_event = threading.Event()

    def run(self) -> None:
        try:
            while not self.stop_event.is_set():
                self._drain_tx_queue()
                raw = self.serial_obj.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if line:
                    self.output_queue.put(("line", line))
        except Exception as exc:  # pragma: no cover - hardware dependent
            if not self.stop_event.is_set():
                self.output_queue.put(("error", str(exc)))
        finally:
            try:
                if self.serial_obj.is_open:
                    self.serial_obj.close()
            except Exception:
                pass

    def stop(self) -> None:
        self.stop_event.set()

    def _drain_tx_queue(self) -> None:
        while not self.stop_event.is_set():
            try:
                cmd_char = self.tx_queue.get_nowait()
            except queue.Empty:
                return
            try:
                self.serial_obj.write(cmd_char.encode("ascii"))
                self.serial_obj.flush()
                self.output_queue.put(("tx_done", cmd_char))
            except Exception as exc:  # pragma: no cover - hardware dependent
                self.output_queue.put(("tx_error", f"{cmd_char}:{exc}"))
                return


class LegacyViewerApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Bluetooth Track Viewer (Legacy Python)")
        self.root.geometry("1360x820")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.queue: queue.Queue[tuple[str, str]] = queue.Queue()
        self.tx_queue: queue.Queue[str] = queue.Queue()
        self.serial_obj: serial.Serial | None = None
        self.worker: SerialWorker | None = None

        self.is_replay = False
        self.replay_lines: list[str] = []
        self.replay_index = 0
        self.closed = False

        self.raw_log: list[str] = []
        self.samples: list[dict[str, object]] = []
        self.track_x: list[float] = []
        self.track_y: list[float] = []
        self.plot_track_x: list[float] = []
        self.plot_track_y: list[float] = []
        self.plot_line_x: list[float] = []
        self.plot_line_y: list[float] = []
        self.plot_window_x: deque[float] = deque(maxlen=PLOT_MEDIAN_WINDOW)
        self.plot_window_y: deque[float] = deque(maxlen=PLOT_MEDIAN_WINDOW)
        self.packet_times: deque[float] = deque()
        self.last_packet_clock: float | None = None
        self.last_valid_clock: float | None = None
        self.last_event = ""
        self.last_tx = ""
        self.last_rx = ""
        self.last_status = "Disconnected"
        self.connected_port = ""
        self.malformed_count = 0
        self.filtered_count = 0
        self.last_plot_count = 0
        self.default_axis_range = PLOT_AXIS_HALF_RANGE
        self.plot_dirty = True
        self.log_dirty = True
        self.log_lines: deque[str] = deque(maxlen=120)
        self.last_plot_draw_time = 0.0
        self.last_log_draw_time = 0.0

        self.pending_position: tuple[float, float, float] | None = None
        self.pending_position_clock: float | None = None
        self.smoothed_plot_pose: Telemetry | None = None
        self.command_watch: CommandWatch | None = None
        self.last_telemetry = Telemetry()
        self.last_renderable_pose = Telemetry()
        self.last_debug = DebugFrame()
        self.command_state_text = "Idle"
        self.command_reply_text = "--"
        self.command_diag_text = "--"

        self.port_var = tk.StringVar(value="")
        self.manual_port_var = tk.StringVar(value="")
        self.status_var = tk.StringVar(value="Disconnected")
        self.custom_cmd_var = tk.StringVar(value="")
        self.info_vars = {
            "x": tk.StringVar(value="--"),
            "y": tk.StringVar(value="--"),
            "z": tk.StringVar(value="--"),
            "yaw": tk.StringVar(value="--"),
            "mode": tk.StringVar(value="--"),
            "stage": tk.StringVar(value="--"),
            "valid": tk.StringVar(value="--"),
            "last_update": tk.StringVar(value="--"),
            "packet_rate": tk.StringVar(value="0.0 Hz"),
            "status": tk.StringVar(value="Disconnected"),
            "malformed": tk.StringVar(value="0"),
            "filtered": tk.StringVar(value="0"),
            "point_count": tk.StringVar(value="0"),
            "last_plot_count": tk.StringVar(value="0"),
            "last_tx": tk.StringVar(value="--"),
            "last_rx": tk.StringVar(value="--"),
            "last_event": tk.StringVar(value="--"),
            "command_state": tk.StringVar(value="Idle"),
            "command_reply": tk.StringVar(value="--"),
            "command_diag": tk.StringVar(value="--"),
            "dbg_mode": tk.StringVar(value="--"),
            "dbg_stage": tk.StringVar(value="--"),
            "dbg_filter": tk.StringVar(value="--"),
            "dbg_dist": tk.StringVar(value="--"),
            "dbg_angle": tk.StringVar(value="--"),
            "dbg_yaw_err": tk.StringVar(value="--"),
        }

        self.heading = None

        self._build_ui()
        self.refresh_ports()
        self._update_ui()
        self.root.after(PROCESS_LOOP_MS, self._process_loop)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=3)
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(1, weight=1)

        controls = ttk.Frame(self.root, padding=12)
        controls.grid(row=0, column=0, columnspan=2, sticky="ew")
        controls.columnconfigure(10, weight=1)

        ttk.Label(controls, text="COM").grid(row=0, column=0, padx=(0, 6))

        self.port_box = ttk.Combobox(controls, textvariable=self.port_var, state="readonly", width=14)
        self.port_box.grid(row=0, column=1, padx=(0, 8))

        ttk.Entry(controls, textvariable=self.manual_port_var, width=10).grid(row=0, column=2, padx=(0, 8))
        ttk.Button(controls, text="Refresh COM", command=self.refresh_ports).grid(row=0, column=3, padx=4)
        ttk.Button(controls, text="Connect", command=self.connect).grid(row=0, column=4, padx=4)
        ttk.Button(controls, text="Disconnect", command=self.disconnect).grid(row=0, column=5, padx=4)
        ttk.Button(controls, text="Clear", command=self.clear_session).grid(row=0, column=6, padx=4)
        ttk.Button(controls, text="Save Log", command=self.save_logs).grid(row=0, column=7, padx=4)
        ttk.Button(controls, text="Replay", command=self.replay_log).grid(row=0, column=8, padx=4)

        self.lamp = tk.Canvas(controls, width=20, height=20, highlightthickness=0)
        self.lamp.grid(row=0, column=9, padx=(12, 4))
        self.lamp_oval = self.lamp.create_oval(2, 2, 18, 18, fill="#cc3333", outline="")

        ttk.Label(controls, textvariable=self.status_var, anchor="e").grid(row=0, column=10, sticky="e")

        plot_frame = ttk.LabelFrame(self.root, text="Trajectory", padding=8)
        plot_frame.grid(row=1, column=0, sticky="nsew", padx=(12, 6), pady=(0, 12))
        plot_frame.rowconfigure(0, weight=1)
        plot_frame.columnconfigure(0, weight=1)

        figure = Figure(figsize=(8, 6), dpi=100)
        self.ax = figure.add_subplot(111)
        self.ax.set_title("Legacy X-Y Trajectory")
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.grid(True)
        self.ax.set_aspect("equal", adjustable="box")
        self.ax.set_xlim(-self.default_axis_range, self.default_axis_range)
        self.ax.set_ylim(-self.default_axis_range, self.default_axis_range)

        self.track_line, = self.ax.plot([], [], "-", linewidth=2, color="#12579b", visible=False)
        self.track_points, = self.ax.plot([], [], "o", markersize=5, color="#12579b", visible=False)
        self.current_marker, = self.ax.plot([], [], "o", markersize=10, color="#d9643a", visible=False)

        self.canvas = FigureCanvasTkAgg(figure, master=plot_frame)
        self.canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
        self.canvas.draw_idle()

        side_frame = ttk.Frame(self.root, padding=(6, 0, 12, 12))
        side_frame.grid(row=1, column=1, sticky="nsew")
        side_frame.rowconfigure(0, weight=1)
        side_frame.rowconfigure(1, weight=0)
        side_frame.rowconfigure(2, weight=1)
        side_frame.columnconfigure(0, weight=1)

        info_frame = ttk.LabelFrame(side_frame, text="Telemetry", padding=12)
        info_frame.grid(row=0, column=0, sticky="nsew", pady=(0, 8))
        info_frame.columnconfigure(1, weight=1)

        rows = [
            ("X", "x"),
            ("Y", "y"),
            ("Z", "z"),
            ("Yaw", "yaw"),
            ("Mode", "mode"),
            ("Stage", "stage"),
            ("Valid", "valid"),
            ("Last Update", "last_update"),
            ("Packet Rate", "packet_rate"),
            ("Status", "status"),
            ("Malformed", "malformed"),
            ("Filtered", "filtered"),
            ("Point Count", "point_count"),
            ("Last Plot Count", "last_plot_count"),
            ("Last TX", "last_tx"),
            ("Last RX", "last_rx"),
            ("Last Event", "last_event"),
            ("Cmd State", "command_state"),
            ("Cmd Reply", "command_reply"),
            ("Cmd Diag", "command_diag"),
            ("Dbg Mode", "dbg_mode"),
            ("Dbg Stage", "dbg_stage"),
            ("Dbg Filter", "dbg_filter"),
            ("Dbg Dist", "dbg_dist"),
            ("Dbg Angle", "dbg_angle"),
            ("Dbg YawErr", "dbg_yaw_err"),
        ]
        for row_index, (label_text, key) in enumerate(rows):
            ttk.Label(info_frame, text=label_text + ":", width=13).grid(row=row_index, column=0, sticky="nw", pady=4)
            ttk.Label(info_frame, textvariable=self.info_vars[key], wraplength=220, justify="left").grid(
                row=row_index, column=1, sticky="w", pady=4
            )

        command_frame = ttk.LabelFrame(side_frame, text="Bluetooth Control", padding=12)
        command_frame.grid(row=1, column=0, sticky="ew")
        for col in range(3):
            command_frame.columnconfigure(col, weight=1)

        self._command_button(command_frame, "1", 0, 0, "1")
        self._command_button(command_frame, "2", 0, 1, "2")
        self._command_button(command_frame, "3", 0, 2, "3")
        self._command_button(command_frame, "4", 1, 0, "4")
        self._command_button(command_frame, "5", 1, 1, "5")
        self._command_button(command_frame, "6", 1, 2, "6")
        self._command_button(command_frame, "7", 2, 0, "7")
        self._command_button(command_frame, "H", 2, 1, "H")
        ttk.Label(command_frame, text="to NAV").grid(row=2, column=2, padx=4, pady=4)
        self._command_button(command_frame, "F", 3, 0, "F")
        self._command_button(command_frame, "B", 3, 1, "B")
        self._command_button(command_frame, "S", 3, 2, "S")
        self._command_button(command_frame, "L", 4, 0, "L")
        self._command_button(command_frame, "R", 4, 1, "R")
        ttk.Label(command_frame, text="single char").grid(row=4, column=2, padx=4, pady=4)

        ttk.Entry(command_frame, textvariable=self.custom_cmd_var, width=8).grid(
            row=5, column=0, columnspan=2, sticky="ew", padx=4, pady=(6, 0)
        )
        ttk.Button(command_frame, text="Send", command=self.send_custom_command).grid(
            row=5, column=2, sticky="ew", padx=4, pady=(6, 0)
        )
        ttk.Label(
            command_frame,
            text="F/B/L/R/S: manual mode, current firmware may stop telemetry\n3/4/5/6/7/H: navigation mode\npath_follow firmware: use custom send s/e/u for patterns",
            justify="left",
        ).grid(row=6, column=0, columnspan=3, sticky="w", padx=4, pady=(10, 0))

        log_frame = ttk.LabelFrame(side_frame, text="Serial Log", padding=8)
        log_frame.grid(row=2, column=0, sticky="nsew", pady=(8, 0))
        log_frame.rowconfigure(0, weight=1)
        log_frame.columnconfigure(0, weight=1)
        self.log_widget = scrolledtext.ScrolledText(log_frame, height=10, wrap=tk.WORD, state="disabled")
        self.log_widget.grid(row=0, column=0, sticky="nsew")

    def _command_button(self, parent: ttk.LabelFrame, text: str, row: int, column: int, command_char: str) -> None:
        ttk.Button(parent, text=text, command=lambda c=command_char: self.send_command(c)).grid(
            row=row, column=column, sticky="ew", padx=4, pady=4
        )

    def refresh_ports(self) -> None:
        ports = sorted(port.device for port in list_ports.comports())
        current = self.port_var.get().strip()
        self.port_box["values"] = ports
        if not ports:
            self.port_var.set("")
            return
        if current in ports:
            self.port_var.set(current)
            return
        self.port_var.set(ports[0])

    def resolve_port(self) -> str:
        manual = self.manual_port_var.get().strip().upper()
        if manual:
            return manual
        return self.port_var.get().strip()

    def connect(self) -> None:
        self.stop_replay()
        self.refresh_ports()
        port = self.resolve_port()
        if not port:
            messagebox.showerror("Connect Error", "No Bluetooth COM port is available.")
            return

        self.disconnect(update_status=False)
        try:
            self.serial_obj = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.2)
        except Exception as exc:
            self.serial_obj = None
            self.connected_port = ""
            self.last_status = "Connect failed"
            self.last_event = f"Connect error: {exc}"
            self._update_ui()
            messagebox.showerror("Connect Error", str(exc))
            return

        self.connected_port = port
        self.tx_queue = queue.Queue()
        self.worker = SerialWorker(self.serial_obj, self.queue, self.tx_queue)
        self.worker.start()
        self.last_status = f"Connected: {port} (legacy)"
        self.last_event = f"Connected {port}"
        self._update_ui()

    def disconnect(self, update_status: bool = True) -> None:
        self.stop_replay()
        if self.worker is not None:
            self.worker.stop()
            self.worker.join(timeout=1.0)
            self.worker = None
        if self.serial_obj is not None:
            try:
                if self.serial_obj.is_open:
                    self.serial_obj.close()
            except Exception:
                pass
            self.serial_obj = None
        self.tx_queue = queue.Queue()
        self.connected_port = ""
        self.pending_position = None
        self.pending_position_clock = None
        self.command_watch = None
        self.command_state_text = "Idle"
        self.command_reply_text = "--"
        self.command_diag_text = "--"
        if update_status:
            self.last_status = "Disconnected"
            self._update_ui()

    def clear_session(self) -> None:
        self.raw_log.clear()
        self.samples.clear()
        self.track_x.clear()
        self.track_y.clear()
        self.plot_track_x.clear()
        self.plot_track_y.clear()
        self.plot_line_x.clear()
        self.plot_line_y.clear()
        self.plot_window_x.clear()
        self.plot_window_y.clear()
        self.packet_times.clear()
        self.last_packet_clock = None
        self.last_valid_clock = None
        self.last_event = "Session cleared"
        self.last_tx = ""
        self.last_rx = ""
        self.malformed_count = 0
        self.filtered_count = 0
        self.last_plot_count = 0
        self.pending_position = None
        self.pending_position_clock = None
        self.smoothed_plot_pose = None
        self.command_watch = None
        self.last_telemetry = Telemetry()
        self.last_renderable_pose = Telemetry()
        self.last_debug = DebugFrame()
        self.command_state_text = "Idle"
        self.command_reply_text = "--"
        self.command_diag_text = "--"
        self.plot_dirty = True
        self.log_lines.clear()
        self.log_dirty = True
        self._update_ui()

    def save_logs(self) -> None:
        if not self.raw_log and not self.samples:
            messagebox.showerror("Save Error", "There is no session data to save.")
            return

        target = filedialog.asksaveasfilename(
            title="Save Raw Log",
            defaultextension=".log",
            filetypes=[("Raw Log", "*.log")],
            initialfile="bt_legacy_session.log",
        )
        if not target:
            return

        target_path = Path(target)
        log_path = target_path.with_suffix(".log")
        csv_path = target_path.with_suffix(".csv")

        log_path.write_text("\n".join(self.raw_log) + ("\n" if self.raw_log else ""), encoding="utf-8")
        with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
            writer.writeheader()
            writer.writerows(self.samples)

        self.last_event = f"Saved {log_path.stem}"
        self._update_ui()

    def replay_log(self) -> None:
        target = filedialog.askopenfilename(title="Open Raw Log", filetypes=[("Raw Log", "*.log")])
        if not target:
            return

        lines = [line.strip() for line in Path(target).read_text(encoding="utf-8").splitlines() if line.strip()]
        if not lines:
            messagebox.showerror("Replay Error", "The selected log file is empty.")
            return

        self.disconnect(update_status=False)
        self.clear_session()
        self.is_replay = True
        self.replay_lines = lines
        self.replay_index = 0
        self.last_status = f"Replay: {Path(target).name}"
        self.last_event = "Replay started"
        self._update_ui()
        self.root.after(50, self._replay_tick)

    def stop_replay(self) -> None:
        self.is_replay = False
        self.replay_lines = []
        self.replay_index = 0

    def _replay_tick(self) -> None:
        if self.closed or not self.is_replay:
            return
        if self.replay_index >= len(self.replay_lines):
            self.stop_replay()
            self.last_status = "Replay finished"
            self.last_event = "Replay finished"
            self._update_ui()
            return

        self._process_line(self.replay_lines[self.replay_index])
        self.replay_index += 1
        self.root.after(50, self._replay_tick)

    def send_custom_command(self) -> None:
        cmd = self.custom_cmd_var.get().strip()
        if len(cmd) != 1:
            messagebox.showerror("Command Error", "Send supports exactly one character, such as 1, 3, F, or H.")
            return
        self.send_command(cmd)
        self.custom_cmd_var.set("")

    def send_command(self, cmd_char: str) -> None:
        if self.is_replay:
            messagebox.showerror("Command Error", "Command send is disabled during replay.")
            return
        if self.serial_obj is None or not self.serial_obj.is_open or self.worker is None:
            messagebox.showerror("Command Error", "Connect the Bluetooth COM port before sending commands.")
            return

        now_clock = time.time()
        self.last_tx = cmd_char
        self.last_event = f"Queued command: {cmd_char}"
        self.command_state_text = f"Queued {cmd_char}"
        self.command_reply_text = "--"
        if cmd_char in TRACKED_NAV_COMMANDS:
            self.command_diag_text = f"{cmd_char}: waiting to send"
            self.command_watch = CommandWatch(cmd=cmd_char, queued_clock=now_clock)
        else:
            self.command_diag_text = f"{cmd_char}: command queued"
            self.command_watch = None
        self._append_log("TXQ", cmd_char)
        self.tx_queue.put(cmd_char)
        self._update_ui()

    def _process_loop(self) -> None:
        if self.closed or not self.root.winfo_exists():
            return

        self._expire_pending_position()
        handled = 0
        while handled < MAX_MESSAGES_PER_TICK:
            try:
                message_type, payload = self.queue.get_nowait()
            except queue.Empty:
                break
            handled += 1

            if message_type == "line":
                self._process_line(payload)
            elif message_type == "error":
                self.last_event = f"Read error: {payload}"
                self._append_log("ERR", payload)
            elif message_type == "tx_done":
                if self.connected_port:
                    self.last_status = f"Connected: {self.connected_port} (legacy tx/rx)"
                self.last_event = f"Sent command: {payload}"
                self.command_state_text = f"Sent {payload}"
                if self.command_watch is not None and self.command_watch.cmd == payload:
                    self.command_watch.sent_clock = time.time()
                    if self.last_telemetry.robot_id:
                        self.command_watch.baseline = replace(self.last_telemetry)
                        self.command_diag_text = f"{payload}: sent, observing pose"
                    else:
                        self.command_diag_text = f"{payload}: sent, waiting for telemetry"
                else:
                    self.command_diag_text = f"{payload}: sent"
                self._append_log("TX", payload)
            elif message_type == "tx_error":
                self.last_event = f"Send error: {payload}"
                failed_cmd = payload.split(":", 1)[0]
                self.command_state_text = f"Send error {failed_cmd}"
                self.command_diag_text = payload
                self.command_watch = None
                self._append_log("TXERR", payload)

        self._update_ui()
        self.root.after(PROCESS_LOOP_MS, self._process_loop)

    def _process_line(self, line: str) -> None:
        line = line.strip()
        if not line:
            return

        self._expire_pending_position()
        self.raw_log.append(line)

        debug_frame = self._parse_debug_line(line)
        if debug_frame is not None:
            self.last_debug = debug_frame
            self.last_rx = line
            self.last_event = f"DBG {debug_frame.stage}/{debug_frame.filter_state}"
            self._append_log("DBG", line)
            if self.connected_port and not self.is_replay:
                self.last_status = f"Connected: {self.connected_port} (legacy dbg)"
            return

        position = self._parse_position_line(line)
        if position is not None:
            if self.pending_position is not None:
                self.malformed_count += 1
            self.pending_position = position
            self.pending_position_clock = time.time()
            return

        yaw_value = self._parse_yaw_line(line)
        if yaw_value is not None:
            if self.pending_position is None:
                self.malformed_count += 1
                self.last_event = f"Stray yaw: {line}"
                return

            x, y, z = self.pending_position
            self.pending_position = None
            self.pending_position_clock = None
            telemetry = Telemetry(
                robot_id="legacy",
                dev_millis=float("nan"),
                mode="LEGACY",
                stage="LEGACY",
                valid=True,
                x=x,
                y=y,
                z=z,
                yaw=yaw_value,
            )
            self._append_sample(telemetry)
            return

        self.last_event = line
        self.last_rx = line
        self.command_reply_text = line
        if self.last_tx:
            self.command_state_text = f"Reply after {self.last_tx}"
        if self.command_watch is not None:
            self.command_watch.reply_seen = True
        self._append_log("RSP", line)
        if self.connected_port and not self.is_replay:
            self.last_status = f"Connected: {self.connected_port} (legacy)"

    def _append_sample(self, telemetry: Telemetry) -> None:
        now_clock = time.time()
        self.last_packet_clock = now_clock
        self.last_valid_clock = now_clock
        self.packet_times.append(now_clock)
        while self.packet_times and now_clock - self.packet_times[0] > 1.0:
            self.packet_times.popleft()

        self.last_telemetry = telemetry
        self.track_x.append(telemetry.x)
        self.track_y.append(telemetry.y)
        self._observe_command_motion(telemetry, now_clock)
        self._append_plot_sample(telemetry)
        self.plot_dirty = True
        self.samples.append(
            {
                "pc_time": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now_clock)),
                "robot_id": telemetry.robot_id,
                "dev_millis": telemetry.dev_millis,
                "mode": telemetry.mode,
                "stage": telemetry.stage,
                "valid": int(telemetry.valid),
                "x": telemetry.x,
                "y": telemetry.y,
                "z": telemetry.z,
                "yaw": telemetry.yaw,
            }
        )
        if self.connected_port and not self.is_replay:
            self.last_status = f"Connected: {self.connected_port} (legacy)"

    def _append_plot_sample(self, telemetry: Telemetry) -> None:
        clipped_x = min(max(telemetry.x, -ARENA_HALF_WIDTH), ARENA_HALF_WIDTH)
        clipped_y = min(max(telemetry.y, -ARENA_HALF_HEIGHT), ARENA_HALF_HEIGHT)
        plot_pose = replace(telemetry, x=clipped_x, y=clipped_y)
        if clipped_x != telemetry.x or clipped_y != telemetry.y:
            self.filtered_count += 1
            self._append_log(
                "BOUNDS",
                f"clipped ({telemetry.x:.2f},{telemetry.y:.2f}) to ({clipped_x:.2f},{clipped_y:.2f})",
            )

        self.plot_window_x.append(plot_pose.x)
        self.plot_window_y.append(plot_pose.y)
        filtered_x = statistics.median(self.plot_window_x)
        filtered_y = statistics.median(self.plot_window_y)
        filtered_pose = replace(plot_pose, x=filtered_x, y=filtered_y)

        if not self.plot_track_x:
            self.smoothed_plot_pose = replace(filtered_pose)
            self._accept_plot_sample(self.smoothed_plot_pose)
            return

        assert self.smoothed_plot_pose is not None
        dx = filtered_pose.x - self.smoothed_plot_pose.x
        dy = filtered_pose.y - self.smoothed_plot_pose.y
        jump = math.hypot(dx, dy)
        if jump > PLOT_STEP_CLAMP_DIST:
            self.filtered_count += 1
            scale = PLOT_STEP_CLAMP_DIST / jump
            dx *= scale
            dy *= scale
            self._append_log(
                "FILTER",
                f"jump {jump:.2f} m clamped toward ({filtered_pose.x:.2f},{filtered_pose.y:.2f})",
            )

        smoothed_yaw = self.smoothed_plot_pose.yaw + PLOT_SMOOTH_ALPHA * self._angle_delta(
            filtered_pose.yaw,
            self.smoothed_plot_pose.yaw,
        )
        smoothed_pose = replace(
            filtered_pose,
            x=self.smoothed_plot_pose.x + PLOT_SMOOTH_ALPHA * dx,
            y=self.smoothed_plot_pose.y + PLOT_SMOOTH_ALPHA * dy,
            yaw=smoothed_yaw,
        )
        self.smoothed_plot_pose = smoothed_pose
        self._accept_plot_sample(smoothed_pose)

    def _accept_plot_sample(self, telemetry: Telemetry) -> None:
        self.plot_track_x.append(telemetry.x)
        self.plot_track_y.append(telemetry.y)
        self.plot_line_x.append(telemetry.x)
        self.plot_line_y.append(telemetry.y)
        self.last_renderable_pose = telemetry

    def _inside_arena(self, telemetry: Telemetry) -> bool:
        return abs(telemetry.x) <= ARENA_HALF_WIDTH and abs(telemetry.y) <= ARENA_HALF_HEIGHT

    def _parse_position_line(self, line: str) -> tuple[float, float, float] | None:
        if not line.startswith("(") or not line.endswith(")"):
            return None
        parts = [part.strip() for part in line[1:-1].split(",")]
        if len(parts) != 3:
            return None
        try:
            x, y, z = (float(part) for part in parts)
        except ValueError:
            return None
        return x, y, z

    def _parse_yaw_line(self, line: str) -> float | None:
        try:
            return float(line)
        except ValueError:
            return None

    def _parse_debug_line(self, line: str) -> DebugFrame | None:
        if not line.startswith("#DBG,"):
            return None
        parts = [part.strip() for part in line.split(",")]
        if len(parts) != 12:
            return None
        try:
            return DebugFrame(
                dev_millis=int(parts[1]),
                mode=parts[2],
                stage=parts[3],
                filter_state=parts[4],
                dist=float(parts[5]),
                angle_to_target=float(parts[6]),
                yaw_err=float(parts[7]),
                raw_x=float(parts[8]),
                raw_y=float(parts[9]),
                flt_x=float(parts[10]),
                flt_y=float(parts[11]),
            )
        except ValueError:
            return None

    def _update_ui(self) -> None:
        now = time.time()
        self._expire_pending_position(now)
        self._finalize_command_watch(now)
        self._update_status()
        self._update_info()
        if self.plot_dirty and (now - self.last_plot_draw_time >= PLOT_REFRESH_INTERVAL):
            self._update_plot()
        if self.log_dirty and (now - self.last_log_draw_time >= LOG_REFRESH_INTERVAL):
            self._update_log()

    def _update_status(self) -> None:
        if self.is_replay:
            color = "#2e8b57"
            text = self.last_status
        elif self.serial_obj is None or not self.serial_obj.is_open or self.worker is None:
            color = "#cc3333"
            text = "Disconnected"
        elif self.last_valid_clock is None or time.time() - self.last_valid_clock > 1.0:
            color = "#e0ad1c"
            text = "Connected, waiting"
        else:
            color = "#2e8b57"
            text = self.last_status

        self.lamp.itemconfig(self.lamp_oval, fill=color)
        self.status_var.set(text)
        self.info_vars["status"].set(self.last_status)

    def _update_info(self) -> None:
        if self.last_telemetry.robot_id:
            self.info_vars["x"].set(f"{self.last_telemetry.x:.4f}")
            self.info_vars["y"].set(f"{self.last_telemetry.y:.4f}")
            self.info_vars["z"].set(f"{self.last_telemetry.z:.4f}")
            self.info_vars["yaw"].set(f"{self.last_telemetry.yaw:.4f}")
            self.info_vars["mode"].set(self.last_telemetry.mode)
            self.info_vars["stage"].set(self.last_telemetry.stage)
            self.info_vars["valid"].set(str(int(self.last_telemetry.valid)))
        else:
            for key in ("x", "y", "z", "yaw", "mode", "stage", "valid"):
                self.info_vars[key].set("--")

        if self.last_packet_clock is None:
            self.info_vars["last_update"].set("--")
        else:
            age = max(time.time() - self.last_packet_clock, 0.0)
            self.info_vars["last_update"].set(f"{age:.1f} s ago")

        self.info_vars["packet_rate"].set(f"{len(self.packet_times):.1f} Hz")
        self.info_vars["malformed"].set(str(self.malformed_count))
        self.info_vars["filtered"].set(str(self.filtered_count))
        self.info_vars["point_count"].set(str(len(self.track_x)))
        self.info_vars["last_plot_count"].set(str(self.last_plot_count))
        self.info_vars["last_tx"].set(self.last_tx or "--")
        self.info_vars["last_rx"].set(self.last_rx or "--")
        self.info_vars["last_event"].set(self.last_event or "--")
        self.info_vars["command_state"].set(self.command_state_text)
        self.info_vars["command_reply"].set(self.command_reply_text)
        self.info_vars["command_diag"].set(self.command_diag_text)
        if self.last_debug.mode:
            self.info_vars["dbg_mode"].set(self.last_debug.mode)
            self.info_vars["dbg_stage"].set(self.last_debug.stage)
            self.info_vars["dbg_filter"].set(self.last_debug.filter_state)
            self.info_vars["dbg_dist"].set(f"{self.last_debug.dist:.3f} m")
            self.info_vars["dbg_angle"].set(f"{self.last_debug.angle_to_target:.3f} rad")
            self.info_vars["dbg_yaw_err"].set(f"{self.last_debug.yaw_err:.3f} rad")
        else:
            for key in ("dbg_mode", "dbg_stage", "dbg_filter", "dbg_dist", "dbg_angle", "dbg_yaw_err"):
                self.info_vars[key].set("--")

    def _append_log(self, prefix: str, text: str) -> None:
        timestamp = time.strftime("%H:%M:%S", time.localtime())
        self.log_lines.append(f"[{timestamp}] {prefix}: {text}")
        self.log_dirty = True

    def _expire_pending_position(self, now_clock: float | None = None) -> None:
        if self.pending_position is None or self.pending_position_clock is None:
            return
        if now_clock is None:
            now_clock = time.time()
        if now_clock - self.pending_position_clock < PENDING_POSITION_TIMEOUT:
            return
        self.pending_position = None
        self.pending_position_clock = None
        self.malformed_count += 1
        self.last_event = "Dropped stale position sample"
        self._append_log("DROP", "Stale position without yaw")

    def _observe_command_motion(self, telemetry: Telemetry, now_clock: float) -> None:
        watch = self.command_watch
        if watch is None or watch.sent_clock is None or watch.evaluated:
            return
        if watch.baseline is None:
            watch.baseline = replace(telemetry)
            watch.telemetry_count = 1
            self.command_diag_text = f"{watch.cmd}: sent, observing pose"
            return

        watch.telemetry_count += 1
        dx = telemetry.x - watch.baseline.x
        dy = telemetry.y - watch.baseline.y
        watch.max_position_delta = max(watch.max_position_delta, math.hypot(dx, dy))
        watch.max_yaw_delta = max(
            watch.max_yaw_delta,
            abs(self._angle_delta(telemetry.yaw, watch.baseline.yaw)),
        )
        if now_clock - watch.sent_clock >= COMMAND_OBSERVE_WINDOW:
            self._finalize_command_watch(now_clock)

    def _finalize_command_watch(self, now_clock: float | None = None) -> None:
        watch = self.command_watch
        if watch is None or watch.sent_clock is None or watch.evaluated:
            return
        if now_clock is None:
            now_clock = time.time()
        if now_clock - watch.sent_clock < COMMAND_OBSERVE_WINDOW:
            return

        watch.evaluated = True
        if watch.telemetry_count == 0:
            self.command_diag_text = f"{watch.cmd}: sent, no telemetry within 1.0 s"
        elif (
            watch.max_position_delta <= COMMAND_POSITION_EPSILON
            and watch.max_yaw_delta <= COMMAND_YAW_EPSILON
        ):
            self.command_diag_text = f"{watch.cmd}: sent, telemetry alive but no clear motion"
            self.command_state_text = f"Sent {watch.cmd}, no motion"
        else:
            self.command_diag_text = (
                f"{watch.cmd}: motion seen "
                f"(d={watch.max_position_delta:.3f} m, yaw={watch.max_yaw_delta:.3f} rad)"
            )
        self._append_log("DIAG", self.command_diag_text)

    def _angle_delta(self, current: float, baseline: float) -> float:
        delta = current - baseline
        while delta > math.pi:
            delta -= 2 * math.pi
        while delta < -math.pi:
            delta += 2 * math.pi
        return delta

    def _update_log(self) -> None:
        self.log_widget.configure(state="normal")
        self.log_widget.delete("1.0", tk.END)
        if self.log_lines:
            self.log_widget.insert(tk.END, "\n".join(self.log_lines))
            self.log_widget.see(tk.END)
        self.log_widget.configure(state="disabled")
        self.log_dirty = False
        self.last_log_draw_time = time.time()

    def _update_plot(self) -> None:
        if self.heading is not None:
            self.heading.remove()
            self.heading = None

        if not self.plot_track_x:
            self.track_line.set_data([], [])
            self.track_line.set_visible(False)
            self.track_points.set_data([], [])
            self.track_points.set_visible(False)
            self.current_marker.set_data([], [])
            self.current_marker.set_visible(False)
            self.ax.set_xlim(-self.default_axis_range, self.default_axis_range)
            self.ax.set_ylim(-self.default_axis_range, self.default_axis_range)
            self.last_plot_count = 0
            self.plot_dirty = False
            self.last_plot_draw_time = time.time()
            self.canvas.draw_idle()
            return

        self.track_points.set_data(self.plot_track_x, self.plot_track_y)
        self.track_points.set_visible(True)
        if len(self.plot_line_x) > 1:
            self.track_line.set_data(self.plot_line_x, self.plot_line_y)
            self.track_line.set_visible(True)
        else:
            self.track_line.set_data([], [])
            self.track_line.set_visible(False)

        x = self.last_renderable_pose.x
        y = self.last_renderable_pose.y
        self.current_marker.set_data([x], [y])
        self.current_marker.set_visible(True)

        x_limits, y_limits = self._compute_axes_limits()
        self.ax.set_xlim(*x_limits)
        self.ax.set_ylim(*y_limits)

        arrow_length = max(x_limits[1] - x_limits[0], y_limits[1] - y_limits[0], 0.5) * 0.08
        self.heading = self.ax.quiver(
            [x],
            [y],
            [arrow_length * math.cos(self.last_renderable_pose.yaw)],
            [arrow_length * math.sin(self.last_renderable_pose.yaw)],
            angles="xy",
            scale_units="xy",
            scale=1,
            color="#228b52",
            width=0.004,
        )

        self.last_plot_count = len(self.plot_track_x)
        self.plot_dirty = False
        self.last_plot_draw_time = time.time()
        self.canvas.draw_idle()

    def _compute_axes_limits(self) -> tuple[tuple[float, float], tuple[float, float]]:
        return (
            (-self.default_axis_range, self.default_axis_range),
            (-self.default_axis_range, self.default_axis_range),
        )

    def on_close(self) -> None:
        self.closed = True
        self.disconnect(update_status=False)
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    LegacyViewerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
