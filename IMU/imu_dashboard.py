"""Live Tkinter dashboard for ESP32-C3 IMU telemetry over UART or BLE."""

from __future__ import annotations

import asyncio
import math
import queue
import re
import struct
import threading
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

try:
    from bleak import BleakClient, BleakScanner
except ImportError:
    BleakClient = None
    BleakScanner = None


BAUD_RATE = 115200
BLE_NAME = "C3-BLE-IMU"
BLE_IMU_UUID = "12345678-1234-5678-1234-56789abcdef2"
BLE_HALL_UUID = "12345678-1234-5678-1234-56789abcdef3"
HALL_RE = re.compile(r"\bHALL COUNT=(\d+) LEVEL=([01])\b")
LED_THRESHOLD_G = 1.0
LED_DEBOUNCE_SAMPLES = 3
LED_COLOR_ORDER = ("红", "绿", "蓝", "紫")
SAMPLE_RE = re.compile(
    r"A\[\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*\]"
    r"\s*T\[\s*(-?\d+)\s*\]"
    r"\s*G\[\s*(-?\d+)\s*,\s*(-?\d+)\s*,\s*(-?\d+)\s*\]"
    r".*?ACC\[g\]=\s*([+-]?[\d.]+)\s*,\s*([+-]?[\d.]+)\s*,\s*([+-]?[\d.]+)"
    r"\s+GYRO\[dps\]=\s*([+-]?[\d.]+)\s*,\s*([+-]?[\d.]+)\s*,\s*([+-]?[\d.]+)"
    r"\s+TEMP\[C\]=\s*([+-]?[\d.]+)"
    r"\s+ANGLE\[deg\]=\s*([+-]?[\d.]+)\s*,\s*([+-]?[\d.]+)\s*,\s*([+-]?[\d.]+)"
    r"\s+INT=0x([0-9A-Fa-f]+)"
)


def parse_sample(line: str) -> dict[str, object] | None:
    """Parse a telemetry line, allowing terminal prefixes or wrapped RAW labels."""
    match = SAMPLE_RE.search(line)
    if not match:
        return None
    values = match.groups()
    nums = [float(value) for value in values[:17]]
    return {
        "acc_raw": tuple(int(v) for v in nums[0:3]),
        "temp_raw": int(nums[3]),
        "gyro_raw": tuple(int(v) for v in nums[4:7]),
        "acc": tuple(nums[7:10]),
        "gyro": tuple(nums[10:13]),
        "temp_c": nums[13],
        "angles": tuple(nums[14:17]),
        "int_status": int(values[17], 16),
    }


def parse_ble_sample(frame: bytes) -> dict[str, object] | None:
    """Decode the firmware's 20-byte little-endian IMU characteristic."""
    if len(frame) != 20:
        return None
    ax, ay, az, gx, gy, gz, temp, roll, pitch, yaw = struct.unpack("<10h", frame)
    return {
        "acc_raw": (ax, ay, az),
        "gyro_raw": (gx, gy, gz),
        "acc": (ax / 16384.0, ay / 16384.0, az / 16384.0),
        "gyro": (gx / 131.0, gy / 131.0, gz / 131.0),
        "temp_c": temp / 100.0,
        "angles": (roll / 100.0, pitch / 100.0, yaw / 100.0),
        # These fields are present on UART but absent from the BLE frame.
        "temp_raw": None,
        "int_status": None,
    }


def parse_hall_line(line: str) -> tuple[int, int] | None:
    """Parse the independent Hall UART heartbeat, even without IMU samples."""
    match = HALL_RE.search(line)
    return (int(match[1]), int(match[2])) if match else None


def parse_hall_sample(frame: bytes) -> tuple[int, int] | None:
    """Read uint32 pulse count plus the current GPIO10 level from BLE."""
    if len(frame) != 5 or frame[4] not in (0, 1):
        return None
    return struct.unpack("<IB", frame)


class LedSimulator:
    """Mirror the firmware's GPIO8 WS2812 debounce and strobe state machine."""

    def __init__(self) -> None:
        self.active = False
        self.pending_state = False
        self.pending_samples = 0
        self.strobe_step = 0

    def step(self, accel: tuple[float, float, float]) -> str | None:
        requested = any(axis > LED_THRESHOLD_G or axis < -LED_THRESHOLD_G for axis in accel)
        if requested == self.active:
            self.pending_samples = 0
        else:
            if requested != self.pending_state:
                self.pending_state = requested
                self.pending_samples = 1
            else:
                self.pending_samples += 1
            if self.pending_samples >= LED_DEBOUNCE_SAMPLES:
                self.active = requested
                self.pending_samples = 0
                self.strobe_step = 0

        if not self.active:
            self.strobe_step = 0
            return None
        color = (
            LED_COLOR_ORDER[(self.strobe_step // 2) % len(LED_COLOR_ORDER)]
            if self.strobe_step % 2 == 0 else None
        )
        self.strobe_step += 1
        return color


class ImuDashboard(tk.Tk):
    BG = "#101820"
    PANEL = "#182630"
    PANEL_ALT = "#1d303c"
    TEXT = "#e7f1f5"
    MUTED = "#9bb0bb"
    CYAN = "#40d9e6"
    BLUE = "#64a9ff"
    ORANGE = "#ffb454"
    GREEN = "#5ee0a0"
    RED = "#ff6b76"
    LED_COLORS = {"红": "#eb6263", "绿": "#0aac23", "蓝": "#338ced", "紫": "#b04bdb"}
    LED_OFF = "#283842"

    def __init__(self) -> None:
        super().__init__()
        self.title("ESP32-C3 · IMU 实时仪表盘")
        self.geometry("1180x790")
        self.minsize(960, 680)
        self.configure(bg=self.BG)

        self.events: queue.Queue[tuple[int, str, object]] = queue.Queue()
        self.generation = 0  # Ignore events from an earlier scan or connection.
        self.stop_reader = threading.Event()
        self.port = None
        self.connected = False  # Also true while BLE is connecting.
        self.ble_devices: dict[str, object] = {}
        self.sample: dict[str, object] | None = None
        self.hall_last_count: int | None = None
        self.led_simulator = LedSimulator()
        self.transport_var = tk.StringVar(value="串口")
        self.endpoint_var = tk.StringVar()
        self.endpoint_label_var = tk.StringVar(value="串口")
        self.status_var = tk.StringVar(value="未连接")
        self.updated_var = tk.StringVar(value="等待传感器数据")
        self.value_vars: dict[str, tk.StringVar] = {}

        self._configure_style()
        self._build_ui()
        self.refresh_ports()
        self.after(50, self._process_events)
        self.protocol("WM_DELETE_WINDOW", self._close)

    def _configure_style(self) -> None:
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TFrame", background=self.BG)
        style.configure("Panel.TFrame", background=self.PANEL)
        style.configure("TLabel", background=self.BG, foreground=self.TEXT, font=("Segoe UI", 10))
        style.configure("Muted.TLabel", background=self.BG, foreground=self.MUTED, font=("Segoe UI", 9))
        style.configure("Title.TLabel", background=self.BG, foreground=self.TEXT, font=("Segoe UI Semibold", 22))
        style.configure("Section.TLabel", background=self.PANEL, foreground=self.MUTED, font=("Segoe UI Semibold", 10))
        style.configure("Value.TLabel", background=self.PANEL, foreground=self.TEXT, font=("Consolas", 15, "bold"))
        style.configure("Big.TLabel", background=self.PANEL, foreground=self.CYAN, font=("Consolas", 28, "bold"))
        style.configure("TButton", font=("Segoe UI Semibold", 10), padding=(12, 7))
        style.configure("TCombobox", padding=5)

    def _build_ui(self) -> None:
        header = ttk.Frame(self, padding=(22, 18, 22, 12))
        header.pack(fill="x")
        title_box = ttk.Frame(header)
        title_box.pack(side="left")
        ttk.Label(title_box, text="IMU 实时仪表盘", style="Title.TLabel").pack(anchor="w")
        ttk.Label(title_box, text="MPU6050 / MPU6500 · ESP32-C3", style="Muted.TLabel").pack(anchor="w", pady=(2, 0))

        controls = ttk.Frame(header)
        controls.pack(side="right", anchor="e")
        ttk.Label(controls, text="连接方式", style="Muted.TLabel").grid(row=0, column=0, padx=(0, 6))
        self.transport_box = ttk.Combobox(
            controls, textvariable=self.transport_var, values=("串口", "蓝牙 BLE"),
            width=12, state="readonly"
        )
        self.transport_box.grid(row=0, column=1, sticky="w", pady=(0, 7))
        self.transport_box.bind("<<ComboboxSelected>>", self._on_transport_change)
        ttk.Label(controls, textvariable=self.endpoint_label_var, style="Muted.TLabel").grid(
            row=1, column=0, padx=(0, 6)
        )
        self.port_box = ttk.Combobox(controls, textvariable=self.endpoint_var, width=28, state="readonly")
        self.port_box.grid(row=1, column=1, padx=(0, 7))
        self.refresh_button = ttk.Button(controls, text="刷新", command=self.refresh_ports)
        self.refresh_button.grid(row=1, column=2, padx=(0, 7))
        self.connect_button = ttk.Button(controls, text="连接", command=self.toggle_connection)
        self.connect_button.grid(row=1, column=3)
        ttk.Label(controls, textvariable=self.status_var, style="Muted.TLabel").grid(
            row=2, column=0, columnspan=4, sticky="e", pady=(7, 0)
        )

        body = ttk.Frame(self, padding=(22, 4, 22, 12))
        body.pack(fill="both", expand=True)
        self.body_canvas = tk.Canvas(body, bg=self.BG, bd=0, highlightthickness=0)
        self.body_canvas.pack(side="left", fill="both", expand=True)
        scrollbar = ttk.Scrollbar(body, orient="vertical", command=self.body_canvas.yview)
        scrollbar.pack(side="right", fill="y")
        self.body_canvas.configure(yscrollcommand=scrollbar.set)
        columns = ttk.Frame(self.body_canvas)
        window = self.body_canvas.create_window((0, 0), window=columns, anchor="nw")
        columns.bind("<Configure>", lambda _event: self.body_canvas.configure(scrollregion=self.body_canvas.bbox("all")))
        self.body_canvas.bind("<Configure>", lambda event: self.body_canvas.itemconfigure(window, width=event.width))
        self.bind("<MouseWheel>", self._scroll_body)

        left = ttk.Frame(columns)
        left.pack(side="left", fill="both", expand=True, padx=(0, 14))
        right = ttk.Frame(columns, width=390)
        right.pack(side="right", fill="y")
        right.pack_propagate(False)

        self._make_sensor_card(left, "加速度计", "acc", ("X", "Y", "Z"), "g", "acc_raw")
        self._make_led_card(left)
        self._make_hall_card(left)
        self._make_sensor_card(left, "陀螺仪", "gyro", ("X", "Y", "Z"), "°/s", "gyro_raw")
        self._make_orientation_card(left)
        self._make_misc_card(left)
        self._make_compass(right)
        self._make_accel_vector(right)

        footer = ttk.Frame(self, padding=(22, 0, 22, 14))
        footer.pack(fill="x")
        ttk.Label(footer, textvariable=self.updated_var, style="Muted.TLabel").pack(side="left")
        ttk.Label(footer, text="串口 115200 baud · 蓝牙 BLE GATT", style="Muted.TLabel").pack(side="right")

    def _scroll_body(self, event) -> None:
        if self.body_canvas.yview() != (0.0, 1.0):
            self.body_canvas.yview_scroll(-1 if event.delta > 0 else 1, "units")

    def _panel(self, parent: ttk.Frame, title: str) -> ttk.Frame:
        frame = ttk.Frame(parent, style="Panel.TFrame", padding=14)
        frame.pack(fill="x", pady=(0, 10))
        ttk.Label(frame, text=title.upper(), style="Section.TLabel").pack(anchor="w", pady=(0, 10))
        return frame

    def _make_sensor_card(
        self, parent: ttk.Frame, title: str, key: str,
        axes: tuple[str, str, str], unit: str, raw_key: str
    ) -> None:
        frame = self._panel(parent, title)
        row = ttk.Frame(frame, style="Panel.TFrame")
        row.pack(fill="x")
        for index, axis in enumerate(axes):
            row.columnconfigure(index, weight=1)
            cell = ttk.Frame(row, style="Panel.TFrame")
            cell.grid(row=0, column=index, sticky="ew", padx=(0 if index == 0 else 8, 0))
            ttk.Label(cell, text=axis, style="Section.TLabel").pack(anchor="w")
            var = tk.StringVar(value="—")
            self.value_vars[f"{key}_{axis.lower()}"] = var
            ttk.Label(cell, textvariable=var, style="Value.TLabel").pack(anchor="w", pady=(3, 0))
            raw_var = tk.StringVar(value="RAW —")
            self.value_vars[f"{key}_{axis.lower()}_raw"] = raw_var
            ttk.Label(cell, textvariable=raw_var, style="Muted.TLabel").pack(anchor="w", pady=(3, 0))
        ttk.Label(frame, text=unit, style="Muted.TLabel").pack(anchor="e", pady=(4, 0))

    def _make_orientation_card(self, parent: ttk.Frame) -> None:
        frame = self._panel(parent, "姿态角")
        row = ttk.Frame(frame, style="Panel.TFrame")
        row.pack(fill="x")
        for index, name in enumerate(("ROLL", "PITCH", "YAW")):
            cell = ttk.Frame(row, style="Panel.TFrame")
            cell.grid(row=0, column=index, sticky="ew", padx=(0 if index == 0 else 8, 0))
            row.columnconfigure(index, weight=1)
            ttk.Label(cell, text=name, style="Section.TLabel").pack(anchor="w")
            var = tk.StringVar(value="—")
            self.value_vars[f"angle_{name.lower()}"] = var
            ttk.Label(cell, textvariable=var, style="Value.TLabel").pack(anchor="w", pady=(4, 0))
        ttk.Label(frame, text="偏航角由陀螺仪积分，长时间会产生漂移", style="Muted.TLabel").pack(anchor="w", pady=(9, 0))

    def _make_misc_card(self, parent: ttk.Frame) -> None:
        frame = self._panel(parent, "温度与状态")
        row = ttk.Frame(frame, style="Panel.TFrame")
        row.pack(fill="x")
        temp = ttk.Frame(row, style="Panel.TFrame")
        temp.pack(side="left", fill="x", expand=True)
        ttk.Label(temp, text="芯片温度", style="Section.TLabel").pack(anchor="w")
        self.value_vars["temperature"] = tk.StringVar(value="—")
        ttk.Label(temp, textvariable=self.value_vars["temperature"], style="Big.TLabel").pack(anchor="w", pady=(2, 0))
        self.value_vars["temperature_raw"] = tk.StringVar(value="RAW —")
        ttk.Label(temp, textvariable=self.value_vars["temperature_raw"], style="Muted.TLabel").pack(anchor="w")

        status = ttk.Frame(row, style="Panel.TFrame")
        status.pack(side="right", fill="x", expand=True, padx=(16, 0))
        ttk.Label(status, text="中断状态寄存器", style="Section.TLabel").pack(anchor="w")
        self.value_vars["interrupt"] = tk.StringVar(value="—")
        ttk.Label(status, textvariable=self.value_vars["interrupt"], style="Value.TLabel").pack(anchor="w", pady=(5, 0))
        self.value_vars["interrupt_bits"] = tk.StringVar(value="等待数据就绪")
        ttk.Label(status, textvariable=self.value_vars["interrupt_bits"], style="Muted.TLabel").pack(anchor="w", pady=(3, 0))

    def _make_led_card(self, parent: ttk.Frame) -> None:
        frame = self._panel(parent, "板载 RGB LED · GPIO8 模拟")
        row = ttk.Frame(frame, style="Panel.TFrame")
        row.pack(fill="x")
        self.led_canvas = tk.Canvas(row, width=72, height=72, bg=self.PANEL, highlightthickness=0)
        self.led_canvas.pack(side="left", padx=(0, 16))
        self.led_glow = self.led_canvas.create_oval(3, 3, 69, 69, outline=self.LED_OFF, width=2)
        self.led_bulb = self.led_canvas.create_oval(10, 10, 62, 62, fill=self.LED_OFF, outline=self.MUTED)
        labels = ttk.Frame(row, style="Panel.TFrame")
        labels.pack(side="left", fill="x", expand=True)
        self.led_status_var = tk.StringVar(value="等待加速度数据 · 灯灭")
        self.led_detail_var = tk.StringVar(value="尚未收到有效采样")
        ttk.Label(labels, textvariable=self.led_status_var, style="Value.TLabel").pack(anchor="w")
        ttk.Label(labels, textvariable=self.led_detail_var, style="Muted.TLabel").pack(anchor="w", pady=(4, 0))
        ttk.Label(
            frame,
            text="任一轴 |a| > 1.0 g，连续 3 次触发 / 停止\n按接收采样估计，并非板端 LED 状态回传",
            style="Muted.TLabel", wraplength=450, justify="left",
        ).pack(anchor="w", pady=(7, 0))

    def _make_hall_card(self, parent: ttk.Frame) -> None:
        frame = self._panel(parent, "霍尔传感器 · GPIO10")
        row = ttk.Frame(frame, style="Panel.TFrame")
        row.pack(fill="x")
        self.hall_count_var = tk.StringVar(value="—")
        self.hall_level_var = tk.StringVar(value="等待霍尔数据")
        ttk.Label(row, textvariable=self.hall_count_var, style="Big.TLabel").pack(side="left", padx=(0, 18))
        ttk.Label(row, textvariable=self.hall_level_var, style="Value.TLabel").pack(side="left")
        ttk.Label(
            frame, text="下降沿计数 · 上电清零 · 低电平视为触发；板端每约 100 ms 更新",
            style="Muted.TLabel", wraplength=450,
        ).pack(anchor="w", pady=(4, 0))

    def _make_compass(self, parent: ttk.Frame) -> None:
        frame = self._panel(parent, "航向指针 · Yaw")
        self.compass = tk.Canvas(frame, height=275, bg=self.PANEL, highlightthickness=0)
        self.compass.pack(fill="both", expand=True)
        self.heading_var = tk.StringVar(value="航向 —°")
        ttk.Label(frame, textvariable=self.heading_var, style="Value.TLabel", anchor="center").pack(fill="x", pady=(4, 0))
        self.compass.bind("<Configure>", lambda _event: self._draw_compass())

    def _make_accel_vector(self, parent: ttk.Frame) -> None:
        frame = self._panel(parent, "加速度矢量 · g")
        self.accel_canvas = tk.Canvas(frame, height=245, bg=self.PANEL, highlightthickness=0)
        self.accel_canvas.pack(fill="both", expand=True)
        self.accel_mag_var = tk.StringVar(value="|a| = — g")
        ttk.Label(frame, textvariable=self.accel_mag_var, style="Value.TLabel", anchor="center").pack(fill="x", pady=(4, 0))
        self.accel_canvas.bind("<Configure>", lambda _event: self._draw_accel())

    def _on_transport_change(self, _event=None) -> None:
        if self.connected:
            return
        self.generation += 1
        self.ble_devices.clear()
        self.endpoint_var.set("")
        self.endpoint_label_var.set("设备" if self.transport_var.get() == "蓝牙 BLE" else "串口")
        self.refresh_button.configure(state="normal")
        self._clear_sample()
        self.refresh_ports()

    def refresh_ports(self) -> None:
        if self.transport_var.get() == "蓝牙 BLE":
            if BleakScanner is None:
                self.port_box["values"] = ()
                self.status_var.set("缺少 bleak，请先安装 IMU/requirements.txt")
                return
            self.port_box["values"] = ()
            self.endpoint_var.set("")
            self.refresh_button.configure(state="disabled")
            self.status_var.set(f"正在扫描 {BLE_NAME}（约 5 秒）…")
            generation = self.generation
            threading.Thread(target=self._scan_ble, args=(generation,), daemon=True).start()
            return

        if list_ports is None:
            self.port_box["values"] = ()
            self.status_var.set("缺少 pyserial，请先安装 IMU/requirements.txt")
            return
        names = [port.device for port in list_ports.comports()]
        self.port_box["values"] = names
        if self.endpoint_var.get() not in names:
            self.endpoint_var.set(names[0] if names else "")
        if not names and not self.connected:
            self.status_var.set("未发现串口")
        elif not self.connected:
            self.status_var.set("选择串口后点击连接")

    def _scan_ble(self, generation: int) -> None:
        try:
            # Advertised name is more reliable than BLEDevice.name on Windows.
            results = asyncio.run(BleakScanner.discover(timeout=5.0, return_adv=True))
            matches = {}
            for device, adv in results.values():
                name = adv.local_name or device.name
                if name == BLE_NAME:
                    matches[f"{name} · {device.address}"] = device
            self.events.put((generation, "devices", matches))
        except Exception as exc:
            self.events.put((generation, "scan_error", str(exc)))

    def toggle_connection(self) -> None:
        if self.connected:
            self._disconnect()
            return
        selected = self.endpoint_var.get().strip()
        if not selected:
            messagebox.showwarning("选择设备", "请先选择串口或扫描到的 ESP32-C3 蓝牙设备。")
            return

        if self.transport_var.get() == "蓝牙 BLE":
            if BleakClient is None:
                messagebox.showerror("缺少依赖", "请安装 IMU/requirements.txt 中的 bleak。")
                return
            device = self.ble_devices.get(selected)
            if device is None:
                self.status_var.set("蓝牙设备已失效，请重新扫描")
                return
            generation = self._begin_connection(f"正在连接 {selected}…")
            threading.Thread(
                target=self._ble_reader, args=(device, self.stop_reader, generation), daemon=True
            ).start()
            return

        if serial is None:
            messagebox.showerror("缺少依赖", "请安装 IMU/requirements.txt 中的 pyserial。")
            return
        try:
            port = serial.Serial(selected, BAUD_RATE, timeout=0.5)
        except Exception as exc:  # pyserial exposes platform-specific open errors
            self.status_var.set(f"连接失败：{exc}")
            return
        self.port = port
        generation = self._begin_connection(f"已连接 {selected} · {BAUD_RATE} baud")
        threading.Thread(target=self._reader, args=(port, self.stop_reader, generation), daemon=True).start()

    def _begin_connection(self, status: str) -> int:
        self.generation += 1
        self.connected = True
        self.stop_reader = threading.Event()
        self._clear_sample()
        self.transport_box.configure(state="disabled")
        self.port_box.configure(state="disabled")
        self.refresh_button.configure(state="disabled")
        self.connect_button.configure(text="断开")
        self.status_var.set(status)
        return self.generation

    def _reader(self, port, stop: threading.Event, generation: int) -> None:
        while not stop.is_set():
            try:
                line = port.readline().decode("utf-8", errors="replace")
            except Exception as exc:
                if not stop.is_set():
                    self.events.put((generation, "error", str(exc)))
                return
            if line:
                hall = parse_hall_line(line)
                if hall is not None:
                    self.events.put((generation, "hall", hall))
                else:
                    sample = parse_sample(line)
                    if sample is not None:
                        self.events.put((generation, "sample", sample))

    def _ble_reader(self, device, stop: threading.Event, generation: int) -> None:
        async def receive() -> None:
            async with BleakClient(device, timeout=15.0) as client:
                if stop.is_set():
                    return

                def on_imu(_characteristic, data: bytearray) -> None:
                    sample = parse_ble_sample(bytes(data))
                    if sample is not None and not stop.is_set():
                        self.events.put((generation, "sample", sample))

                def on_hall(_characteristic, data: bytearray) -> None:
                    reading = parse_hall_sample(bytes(data))
                    if reading is not None and not stop.is_set():
                        self.events.put((generation, "hall", reading))

                await client.start_notify(BLE_IMU_UUID, on_imu)
                await client.start_notify(BLE_HALL_UUID, on_hall)
                initial_hall = parse_hall_sample(bytes(await client.read_gatt_char(BLE_HALL_UUID)))
                if stop.is_set():
                    return
                if initial_hall is not None:
                    self.events.put((generation, "hall_initial", initial_hall))
                self.events.put((generation, "connected", device.address))
                while not stop.is_set() and client.is_connected:
                    await asyncio.sleep(0.2)

        try:
            asyncio.run(receive())
        except Exception as exc:
            if not stop.is_set():
                self.events.put((generation, "error", str(exc)))
        finally:
            if not stop.is_set():
                self.events.put((generation, "disconnected", None))

    def _disconnect(self, status: str = "未连接") -> None:
        self.generation += 1
        self.stop_reader.set()
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
            self.port = None
        self.connected = False
        self.connect_button.configure(text="连接")
        self.transport_box.configure(state="readonly")
        self.port_box.configure(state="readonly")
        self.refresh_button.configure(state="normal")
        self.status_var.set(status)
        self.led_simulator = LedSimulator()
        self._show_led(None, "已断开 · 灯灭", "无实时采样，无法推断板端 LED")
        self.hall_last_count = None
        self.hall_count_var.set("—")
        self.hall_level_var.set("已断开")

    def _clear_sample(self) -> None:
        self.sample = None
        self.led_simulator = LedSimulator()
        self.hall_last_count = None
        self.hall_count_var.set("—")
        self.hall_level_var.set("等待霍尔数据")
        for name, var in self.value_vars.items():
            var.set("RAW —" if name.endswith("_raw") else "—")
        self.value_vars["interrupt_bits"].set("等待数据就绪")
        self.heading_var.set("航向 —°")
        self.accel_mag_var.set("|a| = — g")
        self.updated_var.set("等待传感器数据")
        self._show_led(None, "等待加速度数据 · 灯灭", "尚未收到有效采样")
        self._draw_compass()
        self._draw_accel()

    def _show_led(self, color: str | None, status: str, detail: str) -> None:
        display_color = self.LED_COLORS[color] if color is not None else self.LED_OFF
        self.led_canvas.itemconfigure(self.led_bulb, fill=display_color)
        self.led_canvas.itemconfigure(self.led_glow, outline=display_color)
        self.led_status_var.set(status)
        self.led_detail_var.set(detail)

    def _update_led(self, accel: tuple[float, float, float]) -> None:
        color = self.led_simulator.step(accel)
        if self.led_simulator.active:
            status = f"闪烁中 · {color}亮" if color is not None else "闪烁中 · 间歇熄灭"
            confirmation = (
                f"停止确认 {self.led_simulator.pending_samples}/{LED_DEBOUNCE_SAMPLES}"
                if self.led_simulator.pending_samples else "已触发"
            )
        else:
            status = "未触发 · 灯灭"
            confirmation = (
                f"触发确认 {self.led_simulator.pending_samples}/{LED_DEBOUNCE_SAMPLES}"
                if self.led_simulator.pending_samples else "低于阈值"
            )
        peak = max(abs(axis) for axis in accel)
        self._show_led(color, status, f"最大单轴 {peak:.4f} g · {confirmation}")

    def _update_hall(self, reading: tuple[int, int], *, initial: bool = False) -> None:
        count, level = reading
        # Only discard stale initial GATT reads; a later smaller count can
        # legitimately mean the board rebooted while serial stayed open.
        if initial and self.hall_last_count is not None and count < self.hall_last_count:
            return
        self.hall_last_count = count
        self.hall_count_var.set(f"{count} 次")
        self.hall_level_var.set("低电平 · 触发" if level == 0 else "高电平 · 未触发")

    def _process_events(self) -> None:
        try:
            while True:
                generation, kind, payload = self.events.get_nowait()
                if generation != self.generation:
                    continue
                if kind == "sample":
                    self.sample = payload  # type: ignore[assignment]
                    self._update_values()
                elif kind == "hall":
                    self._update_hall(payload)  # type: ignore[arg-type]
                elif kind == "hall_initial":
                    self._update_hall(payload, initial=True)  # type: ignore[arg-type]
                elif kind == "connected":
                    self.status_var.set(f"已连接 {BLE_NAME} · BLE 通知已开启")
                elif kind == "devices":
                    self.ble_devices = payload  # type: ignore[assignment]
                    names = list(self.ble_devices)
                    self.port_box["values"] = names
                    self.endpoint_var.set(names[0] if names else "")
                    self.refresh_button.configure(state="normal")
                    self.status_var.set(f"发现 {len(names)} 个 {BLE_NAME}" if names else f"未发现 {BLE_NAME}，请确认设备在广播")
                elif kind == "scan_error":
                    self.refresh_button.configure(state="normal")
                    self.status_var.set(f"蓝牙扫描失败：{payload}")
                elif kind == "error":
                    self._disconnect(f"连接错误：{payload}")
                elif kind == "disconnected":
                    self._disconnect("蓝牙连接已断开")
        except queue.Empty:
            pass
        self.after(50, self._process_events)

    def _update_values(self) -> None:
        if self.sample is None:
            return
        sample = self.sample
        for axis, value, raw in zip("xyz", sample["acc"], sample["acc_raw"]):
            self.value_vars[f"acc_{axis}"].set(f"{value:+.3f} g")
            self.value_vars[f"acc_{axis}_raw"].set(f"RAW {raw:+d}")
        for axis, value, raw in zip("xyz", sample["gyro"], sample["gyro_raw"]):
            self.value_vars[f"gyro_{axis}"].set(f"{value:+.2f} °/s")
            self.value_vars[f"gyro_{axis}_raw"].set(f"RAW {raw:+d}")
        for name, value in zip(("roll", "pitch", "yaw"), sample["angles"]):
            self.value_vars[f"angle_{name}"].set(f"{value:+.2f}°")
        self.value_vars["temperature"].set(f"{sample['temp_c']:.2f} °C")
        temp_raw = sample["temp_raw"]
        self.value_vars["temperature_raw"].set(f"RAW {temp_raw}" if temp_raw is not None else "BLE 未传原始温度")
        int_status = sample["int_status"]
        if int_status is None:
            self.value_vars["interrupt"].set("—")
            self.value_vars["interrupt_bits"].set("BLE 帧不包含中断状态")
        else:
            self.value_vars["interrupt"].set(f"0x{int_status:02X}  ·  {int_status:08b}")
            self.value_vars["interrupt_bits"].set("数据就绪" if int_status & 0x01 else "数据未就绪")
        yaw = sample["angles"][2]
        self.heading_var.set(f"航向 {yaw % 360.0:06.2f}°")
        ax, ay, az = sample["acc"]
        self.accel_mag_var.set(f"|a| = {math.sqrt(ax * ax + ay * ay + az * az):.3f} g")
        self.updated_var.set(f"正在实时接收 · {self.transport_var.get()}")
        # UART rounds displayed g to three decimals; the raw counts preserve
        # the firmware's strict > 1.0 g boundary (e.g. 16385 / 16384).
        self._update_led(tuple(raw / 16384.0 for raw in sample["acc_raw"]))
        self._draw_compass()
        self._draw_accel()

    def _draw_compass(self) -> None:
        canvas = self.compass
        canvas.delete("all")
        width = max(canvas.winfo_width(), 260)
        height = max(canvas.winfo_height(), 230)
        cx, cy = width / 2, height / 2
        radius = min(width, height) * 0.36
        canvas.create_oval(cx - radius, cy - radius, cx + radius, cy + radius, outline="#49616d", width=2)
        canvas.create_oval(cx - radius * 0.72, cy - radius * 0.72, cx + radius * 0.72, cy + radius * 0.72, outline="#2c414d")
        for degree in range(0, 360, 15):
            angle = math.radians(degree)
            inner = radius - (11 if degree % 45 == 0 else 5)
            x1, y1 = cx + inner * math.sin(angle), cy - inner * math.cos(angle)
            x2, y2 = cx + radius * math.sin(angle), cy - radius * math.cos(angle)
            canvas.create_line(x1, y1, x2, y2, fill="#78909c" if degree % 45 == 0 else "#3c525d", width=2 if degree % 45 == 0 else 1)
        for label, degree in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
            angle = math.radians(degree)
            x, y = cx + (radius + 20) * math.sin(angle), cy - (radius + 20) * math.cos(angle)
            canvas.create_text(x, y, text=label, fill=self.TEXT, font=("Segoe UI Semibold", 11))
        yaw = self.sample["angles"][2] if self.sample else 0.0
        angle = math.radians(yaw)
        tip_x, tip_y = cx + radius * 0.78 * math.sin(angle), cy - radius * 0.78 * math.cos(angle)
        canvas.create_line(cx, cy, tip_x, tip_y, fill=self.CYAN, width=5, arrow=tk.LAST, arrowshape=(14, 18, 7))
        canvas.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill=self.ORANGE, outline="")
        canvas.create_text(cx, cy + radius * 0.38, text="YAW", fill=self.MUTED, font=("Segoe UI", 9))

    def _draw_accel(self) -> None:
        canvas = self.accel_canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 260)
        height = max(canvas.winfo_height(), 210)
        cx, cy = width / 2, height / 2 + 10
        scale = min(width, height) * 0.34

        # Isometric axes: X down-right, Y down-left and Z upward.
        axes = {
            "X": (0.707, 0.408, self.BLUE),
            "Y": (-0.707, 0.408, self.GREEN),
            "Z": (0.0, -0.816, self.ORANGE),
        }
        for label, (dx, dy, color) in axes.items():
            ex, ey = cx + dx * scale, cy + dy * scale
            canvas.create_line(cx, cy, ex, ey, fill="#6a818d", width=2, arrow=tk.LAST, arrowshape=(9, 12, 5))
            canvas.create_text(ex + dx * 12, ey + dy * 12, text=label, fill=color, font=("Segoe UI Semibold", 10))

        # A 1 g reference circle helps compare the current gravity vector.
        canvas.create_oval(cx - scale * 0.58, cy - scale * 0.58, cx + scale * 0.58, cy + scale * 0.58, outline="#2e424d", dash=(3, 4))
        if self.sample:
            ax, ay, az = self.sample["acc"]
            px = (ax - ay) * 0.707
            py = (ax + ay) * 0.408 - az * 0.816
            length = math.hypot(px, py)
            max_length = scale * 0.92
            if length > max_length:
                px *= max_length / length
                py *= max_length / length
            canvas.create_line(cx, cy, cx + px * scale, cy + py * scale, fill=self.CYAN, width=5, arrow=tk.LAST, arrowshape=(15, 19, 8))
            canvas.create_text(cx, height - 8, text=f"X {ax:+.2f} g   Y {ay:+.2f} g   Z {az:+.2f} g", fill=self.MUTED, font=("Consolas", 9))
        canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=self.TEXT, outline="")

    def _close(self) -> None:
        self._disconnect()
        self.destroy()


if __name__ == "__main__":
    ImuDashboard().mainloop()
