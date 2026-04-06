from __future__ import annotations

import queue
import threading
import time
from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
import pandas as pd
import serial
from serial.tools import list_ports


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


class SerialReader(threading.Thread):
    def __init__(self, serial_obj: serial.Serial, output_queue: queue.Queue[str]) -> None:
        super().__init__(daemon=True)
        self.serial_obj = serial_obj
        self.output_queue = output_queue
        self.stop_event = threading.Event()

    def run(self) -> None:
        try:
            while not self.stop_event.is_set():
                raw = self.serial_obj.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if line:
                    self.output_queue.put(line)
        finally:
            if self.serial_obj is not None and self.serial_obj.is_open:
                self.serial_obj.close()

    def stop(self) -> None:
        self.stop_event.set()


class TrackViewerApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Bluetooth Track Viewer")
        self.root.geometry("1280x760")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.queue: queue.Queue[str] = queue.Queue()
        self.reader: SerialReader | None = None
        self.is_replay = False
        self.replay_lines: list[str] = []
        self.replay_index = 0

        self.raw_log: list[str] = []
        self.samples: list[dict[str, object]] = []
        self.track_x: list[float] = []
        self.track_y: list[float] = []
        self.packet_times: deque[float] = deque()
        self.last_packet_clock: float | None = None
        self.last_valid_clock: float | None = None
        self.last_event = ""
        self.last_status = "Disconnected"
        self.malformed_count = 0
        self.last_telemetry = Telemetry()
        self.last_renderable_pose = Telemetry()

        self.status_var = tk.StringVar(value="Disconnected")
        self.port_var = tk.StringVar()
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
            "last_event": tk.StringVar(value="--"),
        }

        self._build_ui()
        self._refresh_ports()
        self._update_ui()
        self.root.after(100, self._process_loop)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=3)
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(1, weight=1)

        controls = ttk.Frame(self.root, padding=12)
        controls.grid(row=0, column=0, columnspan=2, sticky="ew")
        controls.columnconfigure(8, weight=1)

        ttk.Label(controls, text="COM").grid(row=0, column=0, padx=(0, 6))
        self.port_box = ttk.Combobox(controls, textvariable=self.port_var, state="readonly", width=18)
        self.port_box.grid(row=0, column=1, padx=(0, 8))

        ttk.Button(controls, text="Connect", command=self.connect).grid(row=0, column=2, padx=4)
        ttk.Button(controls, text="Disconnect", command=self.disconnect).grid(row=0, column=3, padx=4)
        ttk.Button(controls, text="Clear", command=self.clear_session).grid(row=0, column=4, padx=4)
        ttk.Button(controls, text="Save Log", command=self.save_logs).grid(row=0, column=5, padx=4)
        ttk.Button(controls, text="Replay", command=self.replay_log).grid(row=0, column=6, padx=4)

        self.lamp = tk.Canvas(controls, width=18, height=18, highlightthickness=0)
        self.lamp.grid(row=0, column=7, padx=(8, 4))
        self.lamp_oval = self.lamp.create_oval(2, 2, 16, 16, fill="#cc3333", outline="")

        ttk.Label(controls, textvariable=self.status_var, anchor="e").grid(row=0, column=8, sticky="e")

        plot_frame = ttk.LabelFrame(self.root, text="Trajectory", padding=8)
        plot_frame.grid(row=1, column=0, sticky="nsew", padx=(12, 6), pady=(0, 12))
        plot_frame.rowconfigure(0, weight=1)
        plot_frame.columnconfigure(0, weight=1)

        figure = Figure(figsize=(8, 6), dpi=100)
        self.ax = figure.add_subplot(111)
        self.ax.set_title("X-Y Trajectory")
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.grid(True)
        self.ax.set_aspect("equal", adjustable="box")
        self.ax.set_xlim(-1, 1)
        self.ax.set_ylim(-1, 1)
        self.track_line, = self.ax.plot([], [], linewidth=2, color="#12579b")
        self.current_marker, = self.ax.plot([], [], "o", markersize=9, color="#d9643a")
        self.heading = self.ax.quiver([], [], [], [], angles="xy", scale_units="xy", scale=1, color="#228b52")

        self.canvas = FigureCanvasTkAgg(figure, master=plot_frame)
        self.canvas.get_tk_widget().grid(row=0, column=0, sticky="nsew")
        self.canvas.draw_idle()

        info_frame = ttk.LabelFrame(self.root, text="Telemetry", padding=12)
        info_frame.grid(row=1, column=1, sticky="nsew", padx=(6, 12), pady=(0, 12))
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
            ("Last Event", "last_event"),
        ]
        for row_index, (label_text, key) in enumerate(rows):
            ttk.Label(info_frame, text=label_text + ":", width=12).grid(row=row_index, column=0, sticky="nw", pady=4)
            ttk.Label(info_frame, textvariable=self.info_vars[key], wraplength=180, justify="left").grid(
                row=row_index, column=1, sticky="w", pady=4
            )

    def _refresh_ports(self) -> None:
        ports = [port.device for port in list_ports.comports()]
        self.port_box["values"] = ports
        if ports:
            if self.port_var.get() not in ports:
                self.port_var.set(ports[0])
        else:
            self.port_var.set("")

    def connect(self) -> None:
        self.stop_replay()
        self._refresh_ports()
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("Connect Error", "No Bluetooth COM port is available.")
            return

        self.disconnect(update_status=False)
        try:
            serial_obj = serial.Serial(port, 115200, timeout=0.2)
        except Exception as exc:
            messagebox.showerror("Connect Error", str(exc))
            self.last_status = "Connect failed"
            self.last_event = f"Connect error: {exc}"
            self._update_ui()
            return

        self.reader = SerialReader(serial_obj, self.queue)
        self.reader.start()
        self.last_status = f"Connected: {port}"
        self.last_event = f"Connected {port}"
        self._update_ui()

    def disconnect(self, update_status: bool = True) -> None:
        self.stop_replay()
        if self.reader is not None:
            self.reader.stop()
            self.reader.join(timeout=1.0)
            self.reader = None
        if update_status:
            self.last_status = "Disconnected"
            self._update_ui()

    def clear_session(self) -> None:
        self.raw_log.clear()
        self.samples.clear()
        self.track_x.clear()
        self.track_y.clear()
        self.packet_times.clear()
        self.last_packet_clock = None
        self.last_valid_clock = None
        self.malformed_count = 0
        self.last_telemetry = Telemetry()
        self.last_renderable_pose = Telemetry()
        self.last_event = "Session cleared"
        self._update_ui()

    def save_logs(self) -> None:
        if not self.raw_log and not self.samples:
            messagebox.showerror("Save Error", "There is no session data to save.")
            return

        target = filedialog.asksaveasfilename(
            title="Save Raw Log",
            defaultextension=".log",
            filetypes=[("Raw Log", "*.log")],
            initialfile="bt_session.log",
        )
        if not target:
            return

        target_path = Path(target)
        log_path = target_path.with_suffix(".log")
        csv_path = target_path.with_suffix(".csv")
        log_path.write_text("\n".join(self.raw_log) + ("\n" if self.raw_log else ""), encoding="utf-8")

        frame = pd.DataFrame(self.samples)
        frame.to_csv(csv_path, index=False)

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
        if not self.is_replay:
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

    def _process_loop(self) -> None:
        while True:
            try:
                line = self.queue.get_nowait()
            except queue.Empty:
                break
            self._process_line(line)

        self._update_ui()
        self.root.after(100, self._process_loop)

    def _process_line(self, line: str) -> None:
        line = line.strip()
        if not line:
            return

        self.raw_log.append(line)

        if line.startswith("@T,"):
            telemetry = self._parse_telemetry(line)
            if telemetry is None:
                self.malformed_count += 1
                return

            now_clock = time.time()
            self.last_packet_clock = now_clock
            self.packet_times.append(now_clock)
            while self.packet_times and now_clock - self.packet_times[0] > 1.0:
                self.packet_times.popleft()

            self.last_telemetry = telemetry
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
            if telemetry.valid:
                self.last_valid_clock = now_clock
                self.last_renderable_pose = telemetry
                self.track_x.append(telemetry.x)
                self.track_y.append(telemetry.y)
            return

        if line.startswith("@E,"):
            parsed_event = self._parse_event(line)
            if parsed_event is None:
                self.malformed_count += 1
                return
            event_code, event_text = parsed_event
            self.last_event = f"{event_code}: {event_text}"
            return

        self.malformed_count += 1

    def _parse_telemetry(self, line: str) -> Telemetry | None:
        parts = line.split(",")
        if len(parts) != 10:
            return None
        try:
            dev_millis = float(parts[2])
            valid_flag = int(parts[5])
            x, y, z, yaw = (float(value) for value in parts[6:10])
        except ValueError:
            return None
        if valid_flag not in (0, 1):
            return None
        return Telemetry(
            robot_id=parts[1],
            dev_millis=dev_millis,
            mode=parts[3],
            stage=parts[4],
            valid=bool(valid_flag),
            x=x,
            y=y,
            z=z,
            yaw=yaw,
        )

    def _parse_event(self, line: str) -> tuple[str, str] | None:
        parts = line.split(",")
        if len(parts) < 5:
            return None
        try:
            float(parts[2])
        except ValueError:
            return None
        return parts[3], ",".join(parts[4:])

    def _update_ui(self) -> None:
        self._update_status()
        self._update_info_panel()
        self._update_plot()

    def _update_status(self) -> None:
        if self.is_replay:
            color = "#2e8b57"
            text = self.last_status
        elif self.reader is None:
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

    def _update_info_panel(self) -> None:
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
        self.info_vars["last_event"].set(self.last_event or "--")

    def _update_plot(self) -> None:
        self.track_line.set_data(self.track_x, self.track_y)

        if self.last_renderable_pose.robot_id:
            x = self.last_renderable_pose.x
            y = self.last_renderable_pose.y
            self.current_marker.set_data([x], [y])

            x_values = self.track_x + [x]
            y_values = self.track_y + [y]
            x_min = min(x_values)
            x_max = max(x_values)
            y_min = min(y_values)
            y_max = max(y_values)
            span = max(x_max - x_min, y_max - y_min, 0.5)
            margin = span * 0.1
            self.ax.set_xlim(x_min - margin, x_max + margin)
            self.ax.set_ylim(y_min - margin, y_max + margin)
            arrow_length = max(self.ax.get_xlim()[1] - self.ax.get_xlim()[0], self.ax.get_ylim()[1] - self.ax.get_ylim()[0], 0.5) * 0.08
            self.heading.set_offsets([[x, y]])
            self.heading.set_UVC(
                [arrow_length * math.cos(self.last_renderable_pose.yaw)],
                [arrow_length * math.sin(self.last_renderable_pose.yaw)],
            )
        else:
            self.current_marker.set_data([], [])
            self.ax.set_xlim(-1, 1)
            self.ax.set_ylim(-1, 1)
            self.heading.set_offsets([[0.0, 0.0]])
            self.heading.set_UVC([0.0], [0.0])

        self.canvas.draw_idle()

    def on_close(self) -> None:
        self.disconnect(update_status=False)
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    TrackViewerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
