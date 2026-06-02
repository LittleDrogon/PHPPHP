#!/usr/bin/env python3
"""
Tkinter controller for the ZLIS57C CANopen closed-loop stepper motor.

Hardware/protocol notes from the ZLIS57C V2.00 manual:
  - CANopen over CAN 2.0A, default bitrate: 500 kbit/s
  - SDO RX COB-ID: 0x600 + node id
  - SDO TX COB-ID: 0x580 + node id
  - Main CiA402 objects:
      6040h control word, 6041h status word, 6060h mode
      607Ah target position, 60FFh target velocity
      6081h max velocity, 6083h accel time, 6084h decel time
      6098h homing method, 6099h homing speeds, 609Ah homing accel/decel

Requirements:
  pip install python-can

Linux SocketCAN example:
  sudo ip link set can0 up type can bitrate 500000
  python3 zlis57c_tkinter_controller.py

Safety:
  Test with the motor unloaded first and keep an external emergency-stop
  circuit available. This program sends bus commands; it cannot replace
  physical safety wiring.
"""

from __future__ import annotations

import queue
import threading
import time
from dataclasses import dataclass
from typing import Callable, Dict, Optional

try:
    import tkinter as tk
    from tkinter import messagebox, ttk
except ImportError as exc:  # pragma: no cover - depends on the host Python build
    raise SystemExit(
        "缺少 tkinter。请先安装 Python Tk 支持：\n"
        "  Ubuntu/Debian: sudo apt install python3-tk\n"
        "  macOS: 建议安装 python.org 官方 Python，或确认当前 Python 编译时包含 Tk\n"
    ) from exc

try:
    import can  # type: ignore
except ImportError:  # pragma: no cover - shown in the GUI at runtime
    can = None


SDO_WRITE_COMMANDS = {
    1: 0x2F,
    2: 0x2B,
    3: 0x27,
    4: 0x23,
}

SDO_READ_LENGTHS = {
    0x4F: 1,
    0x4B: 2,
    0x47: 3,
    0x43: 4,
}


@dataclass(frozen=True)
class ObjectInfo:
    index: int
    subindex: int
    size: int
    signed: bool = False


OBJECTS: Dict[str, ObjectInfo] = {
    "error_register": ObjectInfo(0x1001, 0x00, 1),
    "motor_state": ObjectInfo(0x2001, 0x00, 2),
    "inputs": ObjectInfo(0x2003, 0x00, 2),
    "outputs": ObjectInfo(0x2004, 0x00, 2),
    "start_speed": ObjectInfo(0x200E, 0x00, 2),
    "control_word": ObjectInfo(0x6040, 0x00, 2),
    "status_word": ObjectInfo(0x6041, 0x00, 2),
    "fault_code": ObjectInfo(0x603F, 0x00, 2),
    "mode": ObjectInfo(0x6060, 0x00, 1, signed=True),
    "mode_display": ObjectInfo(0x6061, 0x00, 1, signed=True),
    "actual_position": ObjectInfo(0x6064, 0x00, 4, signed=True),
    "actual_velocity": ObjectInfo(0x606C, 0x00, 4, signed=True),
    "target_position": ObjectInfo(0x607A, 0x00, 4, signed=True),
    "max_velocity": ObjectInfo(0x6081, 0x00, 4),
    "accel_time": ObjectInfo(0x6083, 0x00, 4),
    "decel_time": ObjectInfo(0x6084, 0x00, 4),
    "target_velocity": ObjectInfo(0x60FF, 0x00, 4, signed=True),
    "homing_method": ObjectInfo(0x6098, 0x00, 1),
    "homing_speed_fast": ObjectInfo(0x6099, 0x01, 4),
    "homing_speed_slow": ObjectInfo(0x6099, 0x02, 4),
    "homing_accel": ObjectInfo(0x609A, 0x00, 4),
    "homing_offset": ObjectInfo(0x607C, 0x00, 4, signed=True),
    "bus_voltage": ObjectInfo(0x2069, 0x00, 2),
}


class CANopenError(RuntimeError):
    """Raised when a CANopen SDO/NMT operation fails."""


class ZLIS57CClient:
    def __init__(self, log: Callable[[str], None]) -> None:
        self.bus = None
        self.node_id = 1
        self.log = log
        self._lock = threading.Lock()

    @property
    def connected(self) -> bool:
        return self.bus is not None

    def connect(self, interface: str, channel: str, bitrate: int, node_id: int) -> None:
        if can is None:
            raise CANopenError("缺少 python-can：请先运行 pip install python-can")
        if not 1 <= node_id <= 127:
            raise CANopenError("节点 ID 必须在 1-127 之间")

        self.disconnect()
        self.node_id = node_id
        self.bus = can.Bus(interface=interface, channel=channel, bitrate=bitrate)
        self.log(f"已连接 CAN：interface={interface}, channel={channel}, bitrate={bitrate}, node={node_id}")

    def disconnect(self) -> None:
        if self.bus is not None:
            try:
                self.bus.shutdown()
            finally:
                self.bus = None

    def _require_bus(self):
        if self.bus is None:
            raise CANopenError("尚未连接 CAN 总线")
        return self.bus

    def nmt(self, command: int, node_id: int = 0) -> None:
        bus = self._require_bus()
        message = can.Message(arbitration_id=0x000, data=[command & 0xFF, node_id & 0x7F], is_extended_id=False)
        with self._lock:
            bus.send(message)
        self.log(f"NMT -> command=0x{command:02X}, node={node_id}")

    def write_object(self, name: str, value: int) -> None:
        info = OBJECTS[name]
        self.write_sdo(info.index, info.subindex, value, info.size, info.signed)

    def read_object(self, name: str) -> int:
        info = OBJECTS[name]
        return self.read_sdo(info.index, info.subindex, info.signed)

    def write_sdo(self, index: int, subindex: int, value: int, size: int, signed: bool = False) -> None:
        if size not in SDO_WRITE_COMMANDS:
            raise CANopenError(f"不支持的写入长度：{size}")
        bus = self._require_bus()
        command = SDO_WRITE_COMMANDS[size]
        try:
            raw = int(value).to_bytes(size, byteorder="little", signed=signed)
        except OverflowError as exc:
            raise CANopenError(f"数值 {value} 超出 {size} 字节范围") from exc

        data = [command, index & 0xFF, (index >> 8) & 0xFF, subindex & 0xFF]
        data.extend(raw)
        data.extend([0x00] * (8 - len(data)))

        with self._lock:
            self._drain_pending_rx()
            bus.send(can.Message(arbitration_id=0x600 + self.node_id, data=data, is_extended_id=False))
            response = self._recv_sdo_response(index, subindex)

        if response.data[0] != 0x60:
            self._raise_from_sdo_response(response, index, subindex)
        self.log(f"SDO 写入 0x{index:04X}:{subindex:02X} = {value}")

    def read_sdo(self, index: int, subindex: int, signed: bool = False) -> int:
        bus = self._require_bus()
        data = [0x40, index & 0xFF, (index >> 8) & 0xFF, subindex & 0xFF, 0, 0, 0, 0]

        with self._lock:
            self._drain_pending_rx()
            bus.send(can.Message(arbitration_id=0x600 + self.node_id, data=data, is_extended_id=False))
            response = self._recv_sdo_response(index, subindex)

        command = response.data[0]
        if command not in SDO_READ_LENGTHS:
            self._raise_from_sdo_response(response, index, subindex)
        size = SDO_READ_LENGTHS[command]
        value = int.from_bytes(bytes(response.data[4 : 4 + size]), byteorder="little", signed=signed)
        self.log(f"SDO 读取 0x{index:04X}:{subindex:02X} -> {value}")
        return value

    def initialize_drive(self) -> None:
        self.nmt(0x01, 0)
        time.sleep(0.05)
        for word in (0x0000, 0x0006, 0x0007, 0x000F):
            self.write_object("control_word", word)
            time.sleep(0.05)
        self.log("驱动器状态机初始化完成")

    def enable_drive(self) -> None:
        for word in (0x0006, 0x0007, 0x000F):
            self.write_object("control_word", word)
            time.sleep(0.05)
        self.log("电机已使能")

    def disable_voltage(self) -> None:
        self.write_object("control_word", 0x0000)
        self.log("已发送 Disable voltage / 释放命令")

    def fault_reset(self) -> None:
        self.write_object("control_word", 0x0080)
        time.sleep(0.05)
        self.write_object("control_word", 0x0006)
        self.log("已发送故障复位")

    def run_velocity(self, target_rpm: int, accel_ms: int, decel_ms: int, start_rpm: int) -> None:
        self.write_object("accel_time", accel_ms)
        self.write_object("decel_time", decel_ms)
        self.write_object("start_speed", start_rpm)
        self.write_object("mode", 3)
        self.enable_drive()
        self.write_object("target_velocity", target_rpm)
        self.write_object("control_word", 0x000F)
        self.log(f"速度模式启动：target={target_rpm} r/min")

    def stop_velocity(self) -> None:
        self.write_object("target_velocity", 0)
        self.write_object("control_word", 0x010F)
        self.log("速度模式停止：目标速度 0，并置位 Halt")

    def move_position(
        self,
        target_pulses: int,
        max_rpm: int,
        accel_ms: int,
        decel_ms: int,
        relative: bool,
    ) -> None:
        self.write_object("accel_time", accel_ms)
        self.write_object("decel_time", decel_ms)
        self.write_object("max_velocity", max_rpm)
        self.write_object("mode", 1)
        self.enable_drive()
        self.write_object("target_position", target_pulses)
        if relative:
            self.write_object("control_word", 0x004F)
            time.sleep(0.05)
            self.write_object("control_word", 0x005F)
            mode_label = "相对"
        else:
            self.write_object("control_word", 0x000F)
            time.sleep(0.05)
            self.write_object("control_word", 0x001F)
            mode_label = "绝对"
        self.log(f"位置模式启动：{mode_label}运动 target={target_pulses} pul")

    def start_homing(
        self,
        method: int,
        fast_rpm: int,
        slow_rpm: int,
        accel_ms: int,
        offset: int,
    ) -> None:
        self.write_object("homing_method", method)
        self.write_object("homing_speed_fast", fast_rpm)
        self.write_object("homing_speed_slow", slow_rpm)
        self.write_object("homing_accel", accel_ms)
        self.write_object("homing_offset", offset)
        self.write_object("mode", 6)
        self.enable_drive()
        self.write_object("control_word", 0x000F)
        time.sleep(0.05)
        self.write_object("control_word", 0x001F)
        self.log(f"回原点启动：method={method}, fast={fast_rpm}, slow={slow_rpm}")

    def read_status_snapshot(self) -> Dict[str, int]:
        fields = [
            "status_word",
            "mode_display",
            "actual_position",
            "actual_velocity",
            "motor_state",
            "inputs",
            "outputs",
            "error_register",
            "fault_code",
            "bus_voltage",
        ]
        return {field: self.read_object(field) for field in fields}

    def _drain_pending_rx(self) -> None:
        bus = self._require_bus()
        while True:
            message = bus.recv(timeout=0)
            if message is None:
                break

    def _recv_sdo_response(self, index: int, subindex: int, timeout: float = 1.0):
        bus = self._require_bus()
        deadline = time.monotonic() + timeout
        expected_id = 0x580 + self.node_id
        while time.monotonic() < deadline:
            message = bus.recv(timeout=0.05)
            if message is None:
                continue
            if message.arbitration_id != expected_id:
                continue
            if len(message.data) < 4:
                continue
            if message.data[1] == (index & 0xFF) and message.data[2] == ((index >> 8) & 0xFF) and message.data[3] == subindex:
                return message
        raise CANopenError(f"等待 SDO 响应超时：0x{index:04X}:{subindex:02X}")

    def _raise_from_sdo_response(self, response, index: int, subindex: int) -> None:
        if response.data[0] == 0x80 and len(response.data) >= 8:
            abort_code = int.from_bytes(bytes(response.data[4:8]), byteorder="little")
            raise CANopenError(f"SDO Abort 0x{index:04X}:{subindex:02X}, code=0x{abort_code:08X}")
        raise CANopenError(
            f"SDO 响应异常 0x{index:04X}:{subindex:02X}, command=0x{response.data[0]:02X}"
        )


class ZLIS57CApp(ttk.Frame):
    def __init__(self, root: tk.Tk) -> None:
        super().__init__(root, padding=10)
        self.root = root
        self.root.title("ZLIS57C CANopen Tkinter Controller")
        self.root.geometry("980x720")

        self.log_queue: "queue.Queue[str]" = queue.Queue()
        self.client = ZLIS57CClient(self.enqueue_log)
        self.status_vars: Dict[str, tk.StringVar] = {}

        self._build_ui()
        self._poll_log_queue()

    def _build_ui(self) -> None:
        self.grid(row=0, column=0, sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(3, weight=1)

        self._build_connection_frame()
        self._build_state_frame()
        self._build_motion_frames()
        self._build_status_frame()
        self._build_log_frame()

    def _build_connection_frame(self) -> None:
        frame = ttk.LabelFrame(self, text="连接设置", padding=8)
        frame.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 8))
        for col in range(10):
            frame.columnconfigure(col, weight=1 if col in (1, 3) else 0)

        self.interface_var = tk.StringVar(value="socketcan")
        self.channel_var = tk.StringVar(value="can0")
        self.bitrate_var = tk.StringVar(value="500000")
        self.node_var = tk.StringVar(value="1")

        ttk.Label(frame, text="Interface").grid(row=0, column=0, sticky="w")
        ttk.Entry(frame, textvariable=self.interface_var, width=14).grid(row=0, column=1, sticky="ew", padx=4)
        ttk.Label(frame, text="Channel").grid(row=0, column=2, sticky="w")
        ttk.Entry(frame, textvariable=self.channel_var, width=14).grid(row=0, column=3, sticky="ew", padx=4)
        ttk.Label(frame, text="Bitrate").grid(row=0, column=4, sticky="w")
        ttk.Entry(frame, textvariable=self.bitrate_var, width=10).grid(row=0, column=5, sticky="w", padx=4)
        ttk.Label(frame, text="Node ID").grid(row=0, column=6, sticky="w")
        ttk.Entry(frame, textvariable=self.node_var, width=6).grid(row=0, column=7, sticky="w", padx=4)
        ttk.Button(frame, text="连接", command=self.connect).grid(row=0, column=8, padx=4)
        ttk.Button(frame, text="断开", command=self.disconnect).grid(row=0, column=9, padx=4)

        warning = "提示：默认 500Kbps；运行前请确认接线、终端电阻和外部急停电路。"
        ttk.Label(frame, text=warning, foreground="#8a4b00").grid(row=1, column=0, columnspan=10, sticky="w", pady=(6, 0))

    def _build_state_frame(self) -> None:
        frame = ttk.LabelFrame(self, text="驱动器状态机 / NMT", padding=8)
        frame.grid(row=1, column=0, sticky="ew", padx=(0, 4), pady=(0, 8))
        for col in range(4):
            frame.columnconfigure(col, weight=1)

        buttons = [
            ("NMT Start", lambda: self.worker(lambda: self.client.nmt(0x01, 0))),
            ("初始化+使能", lambda: self.worker(self.client.initialize_drive)),
            ("使能", lambda: self.worker(self.client.enable_drive)),
            ("释放/断电压", lambda: self.worker(self.client.disable_voltage)),
            ("故障复位", lambda: self.worker(self.client.fault_reset)),
            ("读取状态", self.read_status),
        ]
        for idx, (label, command) in enumerate(buttons):
            ttk.Button(frame, text=label, command=command).grid(row=idx // 3, column=idx % 3, sticky="ew", padx=4, pady=3)

    def _build_motion_frames(self) -> None:
        velocity = ttk.LabelFrame(self, text="速度模式", padding=8)
        velocity.grid(row=1, column=1, sticky="ew", padx=(4, 0), pady=(0, 8))
        self.velocity_var = tk.StringVar(value="60")
        self.start_speed_var = tk.StringVar(value="5")
        self.vel_accel_var = tk.StringVar(value="100")
        self.vel_decel_var = tk.StringVar(value="100")
        self._labeled_entry(velocity, 0, "目标速度 r/min", self.velocity_var)
        self._labeled_entry(velocity, 1, "起始速度 r/min", self.start_speed_var)
        self._labeled_entry(velocity, 2, "加速时间 ms", self.vel_accel_var)
        self._labeled_entry(velocity, 3, "减速时间 ms", self.vel_decel_var)
        ttk.Button(velocity, text="启动速度", command=self.run_velocity).grid(row=4, column=0, sticky="ew", padx=4, pady=3)
        ttk.Button(velocity, text="停止速度", command=lambda: self.worker(self.client.stop_velocity)).grid(row=4, column=1, sticky="ew", padx=4, pady=3)

        position = ttk.LabelFrame(self, text="位置模式", padding=8)
        position.grid(row=2, column=0, sticky="ew", padx=(0, 4), pady=(0, 8))
        self.position_var = tk.StringVar(value="3200")
        self.pos_speed_var = tk.StringVar(value="120")
        self.pos_accel_var = tk.StringVar(value="100")
        self.pos_decel_var = tk.StringVar(value="100")
        self.relative_var = tk.BooleanVar(value=True)
        self._labeled_entry(position, 0, "目标脉冲 pul", self.position_var)
        self._labeled_entry(position, 1, "最大速度 r/min", self.pos_speed_var)
        self._labeled_entry(position, 2, "加速时间 ms", self.pos_accel_var)
        self._labeled_entry(position, 3, "减速时间 ms", self.pos_decel_var)
        ttk.Checkbutton(position, text="相对运动", variable=self.relative_var).grid(row=4, column=0, sticky="w", padx=4, pady=3)
        ttk.Button(position, text="开始运动", command=self.move_position).grid(row=4, column=1, sticky="ew", padx=4, pady=3)

        homing = ttk.LabelFrame(self, text="回原点模式", padding=8)
        homing.grid(row=2, column=1, sticky="ew", padx=(4, 0), pady=(0, 8))
        self.homing_method_var = tk.StringVar(value="18")
        self.homing_fast_var = tk.StringVar(value="120")
        self.homing_slow_var = tk.StringVar(value="60")
        self.homing_accel_var = tk.StringVar(value="100")
        self.homing_offset_var = tk.StringVar(value="0")
        self._labeled_entry(homing, 0, "模式 17/18/24/29", self.homing_method_var)
        self._labeled_entry(homing, 1, "查找速度 r/min", self.homing_fast_var)
        self._labeled_entry(homing, 2, "慢速 r/min", self.homing_slow_var)
        self._labeled_entry(homing, 3, "加减速 ms", self.homing_accel_var)
        self._labeled_entry(homing, 4, "原点偏移 pul", self.homing_offset_var)
        ttk.Button(homing, text="开始回原点", command=self.start_homing).grid(row=5, column=0, columnspan=2, sticky="ew", padx=4, pady=3)

    def _build_status_frame(self) -> None:
        frame = ttk.LabelFrame(self, text="状态读取", padding=8)
        frame.grid(row=3, column=0, sticky="nsew", padx=(0, 4), pady=(0, 8))
        frame.columnconfigure(1, weight=1)

        labels = [
            ("status_word", "6041 状态字"),
            ("mode_display", "6061 模式显示"),
            ("actual_position", "6064 实际位置"),
            ("actual_velocity", "606C 实际速度"),
            ("motor_state", "2001 电机状态"),
            ("inputs", "2003 输入状态"),
            ("outputs", "2004 输出状态"),
            ("error_register", "1001 错误寄存器"),
            ("fault_code", "603F 故障码"),
            ("bus_voltage", "2069 母线电压"),
        ]
        for row, (key, label) in enumerate(labels):
            self.status_vars[key] = tk.StringVar(value="-")
            ttk.Label(frame, text=label).grid(row=row, column=0, sticky="w", padx=4, pady=2)
            ttk.Label(frame, textvariable=self.status_vars[key]).grid(row=row, column=1, sticky="ew", padx=4, pady=2)

        ttk.Button(frame, text="刷新状态", command=self.read_status).grid(row=len(labels), column=0, columnspan=2, sticky="ew", padx=4, pady=(8, 0))

    def _build_log_frame(self) -> None:
        frame = ttk.LabelFrame(self, text="日志", padding=8)
        frame.grid(row=3, column=1, sticky="nsew", padx=(4, 0), pady=(0, 8))
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(0, weight=1)

        self.log_text = tk.Text(frame, height=18, wrap="word")
        scrollbar = ttk.Scrollbar(frame, orient="vertical", command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scrollbar.set)
        self.log_text.grid(row=0, column=0, sticky="nsew")
        scrollbar.grid(row=0, column=1, sticky="ns")
        ttk.Button(frame, text="清空日志", command=lambda: self.log_text.delete("1.0", tk.END)).grid(row=1, column=0, columnspan=2, sticky="ew", pady=(6, 0))

    def _labeled_entry(self, parent: ttk.LabelFrame, row: int, label: str, variable: tk.StringVar) -> None:
        parent.columnconfigure(1, weight=1)
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=4, pady=3)
        ttk.Entry(parent, textvariable=variable).grid(row=row, column=1, sticky="ew", padx=4, pady=3)

    def connect(self) -> None:
        def task() -> None:
            self.client.connect(
                interface=self.interface_var.get().strip(),
                channel=self.channel_var.get().strip(),
                bitrate=self.parse_int(self.bitrate_var.get(), "Bitrate"),
                node_id=self.parse_int(self.node_var.get(), "Node ID"),
            )

        self.worker(task)

    def disconnect(self) -> None:
        self.client.disconnect()
        self.enqueue_log("已断开 CAN")

    def run_velocity(self) -> None:
        def task() -> None:
            self.client.run_velocity(
                target_rpm=self.parse_int(self.velocity_var.get(), "目标速度"),
                accel_ms=self.parse_int(self.vel_accel_var.get(), "加速时间"),
                decel_ms=self.parse_int(self.vel_decel_var.get(), "减速时间"),
                start_rpm=self.parse_int(self.start_speed_var.get(), "起始速度"),
            )

        self.worker(task)

    def move_position(self) -> None:
        def task() -> None:
            self.client.move_position(
                target_pulses=self.parse_int(self.position_var.get(), "目标脉冲"),
                max_rpm=self.parse_int(self.pos_speed_var.get(), "最大速度"),
                accel_ms=self.parse_int(self.pos_accel_var.get(), "加速时间"),
                decel_ms=self.parse_int(self.pos_decel_var.get(), "减速时间"),
                relative=self.relative_var.get(),
            )

        self.worker(task)

    def start_homing(self) -> None:
        def task() -> None:
            method = self.parse_int(self.homing_method_var.get(), "回原点模式")
            if method not in (17, 18, 24, 29):
                raise CANopenError("回原点模式必须是 17、18、24 或 29")
            self.client.start_homing(
                method=method,
                fast_rpm=self.parse_int(self.homing_fast_var.get(), "查找速度"),
                slow_rpm=self.parse_int(self.homing_slow_var.get(), "慢速"),
                accel_ms=self.parse_int(self.homing_accel_var.get(), "加减速时间"),
                offset=self.parse_int(self.homing_offset_var.get(), "原点偏移"),
            )

        self.worker(task)

    def read_status(self) -> None:
        def task() -> None:
            snapshot = self.client.read_status_snapshot()
            self.root.after(0, lambda: self.update_status(snapshot))

        self.worker(task)

    def update_status(self, snapshot: Dict[str, int]) -> None:
        hex_fields = {"status_word", "inputs", "outputs", "error_register", "fault_code"}
        for key, value in snapshot.items():
            if key in hex_fields:
                self.status_vars[key].set(f"0x{value:04X} ({value})")
            else:
                self.status_vars[key].set(str(value))

    def worker(self, func: Callable[[], None]) -> None:
        def run() -> None:
            try:
                func()
            except Exception as exc:  # GUI boundary: show errors without killing Tk
                error_message = str(exc)
                self.enqueue_log(f"错误：{error_message}")
                self.root.after(0, lambda: messagebox.showerror("操作失败", error_message))

        threading.Thread(target=run, daemon=True).start()

    def enqueue_log(self, message: str) -> None:
        timestamp = time.strftime("%H:%M:%S")
        self.log_queue.put(f"[{timestamp}] {message}")

    def _poll_log_queue(self) -> None:
        while True:
            try:
                message = self.log_queue.get_nowait()
            except queue.Empty:
                break
            self.log_text.insert(tk.END, message + "\n")
            self.log_text.see(tk.END)
        self.root.after(100, self._poll_log_queue)

    @staticmethod
    def parse_int(text: str, field_name: str) -> int:
        try:
            return int(text.strip(), 0)
        except ValueError as exc:
            raise CANopenError(f"{field_name} 必须是整数，可使用 0x 前缀输入十六进制") from exc


def main() -> None:
    root = tk.Tk()
    app = ZLIS57CApp(root)
    root.protocol("WM_DELETE_WINDOW", lambda: (app.disconnect(), root.destroy()))
    root.mainloop()


if __name__ == "__main__":
    main()
