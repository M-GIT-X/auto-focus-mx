"""
autofocus_probe_station_gui.py

用途：
    Windows GUI 程序，用于三轴样品台手动控制 + 相机实时清晰度反馈 + Z 轴自动对焦。

核心功能：
    1. 启动时选择电机串口和摄像头编号。
    2. GUI 中显示相机画面、当前坐标、速度、步长、清晰度实时曲线、自动对焦散点曲线。
    3. 保留手动键盘/按钮移动功能。
    4. 支持设置当前位置为用户原点。
    5. 支持软件急停。注意：软件急停不能替代物理急停。
    6. 自动对焦采用 Z 轴扫描：每个 Z 位置停稳后采样一段时间，用稳健统计值代表该点清晰度，最后回到清晰度最高的位置。
    7. 保留限位读取/解析代码，但默认不启用限位阻挡，因为当前硬件阶段暂无限位。

依赖：
    py -m pip install pyserial opencv-python numpy

运行：
    py autofocus_probe_station_gui.py
或：
    python autofocus_probe_station_gui.py

重要安全提醒：
    - 第一次真实测试请使用非常小的 Z scan range 和 step，例如 range=50, step=10。
    - 自动对焦过程中请一直观察设备，发现异常立即按 GUI 中的“软件急停”或物理急停。
    - 软件急停不能替代物理急停。
    - 当前代码默认 X 轴方向反转，以匹配你们之前观察到的方向问题。
    - 第一次测试建议使用：
    扫描半宽：50 或 80 pulses
    步距：10 pulses
    速度：5%
    停稳：0.35 s
    采样：1.2 s
"""

from __future__ import annotations

import math
import os
import threading
import time
import tkinter as tk
from collections import deque
from dataclasses import dataclass
from tkinter import messagebox, ttk

import cv2
import numpy as np
import serial
import serial.tools.list_ports


# ============================================================
# User settings
# ============================================================

BAUDRATE = 115200
TIMEOUT = 0.25

DEFAULT_STEP_PULSES = 10
DEFAULT_SPEED_PERCENT = 5
MOVE_DONE_TIMEOUT = 3.0

# 当前阶段没有限位，默认不因限位阻挡运动；代码保留，之后硬件到齐可改为 True。
CHECK_IO_BEFORE_EACH_MOVE = False
BLOCK_MOTION_IF_ANY_LIMIT_ACTIVE = False

# 之前现场观察：X 轴操纵方向需要反过来。
INVERT_X_DIRECTION = True

# 相机和显示
CAMERA_DISPLAY_WIDTH = 760
LIVE_FOCUS_HISTORY = 160
AF_HISTORY_MAX_POINTS = 80

# 自动 ROI
AUTO_ROI_COUNT = 8
AUTO_ROI_GRID_ROWS = 5
AUTO_ROI_GRID_COLS = 7
AUTO_ROI_BOX_WIDTH_FRACTION = 0.16
AUTO_ROI_BOX_HEIGHT_FRACTION = 0.16
AUTO_ROI_MARGIN_FRACTION = 0.08
AUTO_ROI_MAX_OVERLAP_IOU = 0.20
AUTO_ROI_MIN_CONTRAST = 4.0
AUTO_ROI_MAX_SATURATION = 0.35

# 清晰度采样
DEFAULT_SETTLE_SECONDS = 0.35
DEFAULT_SAMPLE_SECONDS = 1.20
MIN_SAMPLE_FRAMES = 4

# 安全模式：首次实机测试时限制速度与范围
SAFE_MODE = True
SAFE_MAX_SPEED = 5
SAFE_MAX_MANUAL_STEP = 50
SAFE_MAX_AUTOFOCUS_RANGE = 100
SAFE_MAX_AUTOFOCUS_STEP = 20

# 图像质量检查
MIN_ROI_MEAN_BRIGHTNESS = 10.0
MAX_ROI_MEAN_BRIGHTNESS = 245.0
MAX_SATURATION_FRACTION = 0.35

# OpenCV Windows backend
OPENCV_API = cv2.CAP_DSHOW if hasattr(cv2, "CAP_DSHOW") else cv2.CAP_ANY


# ============================================================
# Protocol basics from stage_keyboard_control_windows.py
# ============================================================

class Axis:
    X = 0x01
    Y = 0x02
    Z = 0x04
    A = 0x08
    ALL = 0xFF


AXIS_VALUE_TO_NAME = {
    Axis.X: "X",
    Axis.Y: "Y",
    Axis.Z: "Z",
    Axis.A: "A",
    Axis.ALL: "ALL",
}

AXIS_NAME_TO_VALUE = {
    "X": Axis.X,
    "Y": Axis.Y,
    "Z": Axis.Z,
}


class Direction:
    POSITIVE = 0x00
    NEGATIVE = 0x01


class StopMode:
    EMERGENCY = 0x49
    DECELERATE = 0x4A


class FunctionCode:
    TEST_CONNECTION = 0x55
    READ_POSITION = 0xCB
    READ_IO = 0xD7
    MOVE_RELATIVE = 0xFA
    STOP = 0xFC
    HOME = 0xD0
    # 新增/扩展功能码（协议）
    DISABLE_REALTIME_POSITION_UPLOAD = 0xD4
    ENABLE_REALTIME_POSITION_UPLOAD = 0xD1
    CLEAR_POSITION = 0xD3
    # 到位反馈（仅识别反馈帧，不用于发送）
    MOVE_DONE = 0xB5


def hex_bytes(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def checksum(data: bytes) -> int:
    return sum(data) & 0xFF


def int_to_4bytes_big_endian(value: int) -> bytes:
    if not (0 <= value <= 0xFFFFFFFF):
        raise ValueError("value 必须在 0 到 0xFFFFFFFF 之间")
    return value.to_bytes(4, byteorder="big", signed=False)


def make_12byte_frame(function_code: int, axis: int = 0x00, data: bytes = b"") -> bytes:
    if len(data) > 6:
        raise ValueError("普通 12 字节帧的数据区最多 6 字节")

    header = bytes([0x3A])
    body = bytes([function_code, axis]) + data.ljust(6, b"\x00")
    check = checksum(header + body)
    return header + body + bytes([check, 0x0D, 0x0A])


def make_test_connection_command() -> bytes:
    return make_12byte_frame(FunctionCode.TEST_CONNECTION, axis=0x00)


def make_read_position_command(axis: int) -> bytes:
    return make_12byte_frame(FunctionCode.READ_POSITION, axis=axis)


def make_read_io_command() -> bytes:
    return make_12byte_frame(FunctionCode.READ_IO, axis=0x00)


def make_move_relative_command(axis: int, direction: int, pulses: int, speed_percent: int) -> bytes:
    if direction not in (Direction.POSITIVE, Direction.NEGATIVE):
        raise ValueError("direction 必须是 0 或 1")
    if pulses < 0:
        raise ValueError("pulses 不能为负")
    if not (1 <= speed_percent <= 100):
        raise ValueError("speed_percent 必须在 1 到 100 之间")

    data = bytes([direction]) + int_to_4bytes_big_endian(pulses) + bytes([speed_percent])
    return make_12byte_frame(FunctionCode.MOVE_RELATIVE, axis=axis, data=data)


def make_stop_command(axis: int = Axis.ALL, mode: int = StopMode.DECELERATE) -> bytes:
    return make_12byte_frame(FunctionCode.STOP, axis=axis, data=bytes([mode]))


def make_disable_realtime_position_upload_command() -> bytes:
    """构造关闭实时位置上传（D4）的 12 字节命令帧。"""
    return make_12byte_frame(FunctionCode.DISABLE_REALTIME_POSITION_UPLOAD, axis=0x00)


def make_enable_realtime_position_upload_command() -> bytes:
    """构造开启实时位置上传（D1）的 12 字节命令帧。"""
    return make_12byte_frame(FunctionCode.ENABLE_REALTIME_POSITION_UPLOAD, axis=0x00)


def make_clear_position_command(axis: int = Axis.ALL) -> bytes:
    """构造软件清零当前位置（D3）的 12 字节命令帧。

    注意：仅保留函数，不在 GUI 中默认调用。
    """
    return make_12byte_frame(FunctionCode.CLEAR_POSITION, axis=axis)


# ============================================================
# Response parsing
# ============================================================

@dataclass
class PositionStatus:
    axis: str
    is_running: bool
    sign: str
    pulses: int
    raw_hex: str

    @property
    def signed_pulses(self) -> int:
        return self.pulses if self.sign == "positive" else -self.pulses


@dataclass
class IOStatus:
    home_active_axes: list[str]
    limit_active_bits: list[int]
    input_active_channels: list[int]
    output_active_channels: list[int]
    limit_16bit: int
    raw_hex: str


def validate_response_frame(frame: bytes, expected_function_code: int | None = None) -> None:
    if len(frame) != 12:
        raise ValueError(f"反馈帧长度不是 12 字节，实际 {len(frame)}：{hex_bytes(frame)}")
    if frame[0] != 0xA3:
        raise ValueError(f"反馈帧头不是 A3，实际 {frame[0]:02X}")
    if frame[-2:] != b"\x0D\x0A":
        raise ValueError(f"反馈帧尾不是 0D 0A，实际 {hex_bytes(frame[-2:])}")
    if expected_function_code is not None and frame[1] != expected_function_code:
        raise ValueError(f"功能码不匹配，期望 {expected_function_code:02X}，实际 {frame[1]:02X}")

    calculated = checksum(frame[:9])
    received = frame[9]
    if calculated != received:
        raise ValueError(f"校验和不匹配，计算 {calculated:02X}，收到 {received:02X}")


def parse_position_response(frame: bytes) -> PositionStatus:
    validate_response_frame(frame, expected_function_code=FunctionCode.READ_POSITION)

    axis_value = frame[2]
    running_flag = frame[3]
    sign_flag = frame[4]
    pulses = int.from_bytes(frame[5:9], byteorder="big", signed=False)

    return PositionStatus(
        axis=AXIS_VALUE_TO_NAME.get(axis_value, f"UNKNOWN({axis_value:02X})"),
        is_running=(running_flag != 0x00),
        sign="positive" if sign_flag == 0x00 else "negative",
        pulses=pulses,
        raw_hex=hex_bytes(frame),
    )


def active_bits_from_byte(value: int, start_index: int = 1) -> list[int]:
    return [start_index + bit for bit in range(8) if value & (1 << bit)]


def active_bits_from_16bit(value: int, start_index: int = 1) -> list[int]:
    return [start_index + bit for bit in range(16) if value & (1 << bit)]


def parse_io_response(frame: bytes) -> IOStatus:
    validate_response_frame(frame, expected_function_code=FunctionCode.READ_IO)

    home_byte = frame[2]
    limit_16bit = int.from_bytes(frame[3:5], byteorder="big", signed=False)
    input_byte = frame[5]
    output_byte = frame[6]

    home_axes = []
    if home_byte & 0x01:
        home_axes.append("X")
    if home_byte & 0x02:
        home_axes.append("Y")
    if home_byte & 0x04:
        home_axes.append("Z")
    if home_byte & 0x08:
        home_axes.append("A")

    return IOStatus(
        home_active_axes=home_axes,
        limit_active_bits=active_bits_from_16bit(limit_16bit),
        input_active_channels=active_bits_from_byte(input_byte),
        output_active_channels=active_bits_from_byte(output_byte),
        limit_16bit=limit_16bit,
        raw_hex=hex_bytes(frame),
    )


# ============================================================
# Stage controller
# ============================================================

class StageController:
    """
    串口控制器。

    simulate=True 时不打开真实串口，便于在没有硬件时测试 GUI 和自动对焦流程。
    """

    def __init__(self, port: str, simulate: bool = False):
        self.port = port
        self.simulate = simulate
        self.ser: serial.Serial | None = None
        self.serial_lock = threading.RLock()
        self.state_lock = threading.RLock()
        self.motion_busy = False
        self.last_command_hex = ""
        self.last_response_hex = ""
        self.last_error = ""
        self.latest_positions: dict[str, PositionStatus | None] = {"X": None, "Y": None, "Z": None}
        self.latest_io_status: IOStatus | None = None
        self._sim_pos = {"X": 0, "Y": 0, "Z": 0}
        self._stop_requested = False

    def open(self) -> None:
        if self.simulate:
            self._update_sim_positions()
            return

        self.ser = serial.Serial(
            port=self.port,
            baudrate=BAUDRATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=TIMEOUT,
        )
        # 清理缓冲区并发送关闭实时位置上传指令，防止之前设备已开启 D1 导致串口中混入位置帧
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        try:
            self.ser.reset_output_buffer()
        except Exception:
            pass

        try:
            # 先清空输入，再发送 D4 关闭实时上传，再清空输入，避免遗留的实时位置帧干扰后续交互
            self.ser.reset_input_buffer()
            self.send_command(make_disable_realtime_position_upload_command(), expect_response=False, clear_input=False)
            self.ser.reset_input_buffer()
        except Exception:
            # 若发送失败则继续，但记录错误由上层处理
            pass

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            self.ser.close()

    def write(self, command: bytes) -> None:
        if self.simulate:
            self.last_command_hex = hex_bytes(command)
            return
        if self.ser is None or not self.ser.is_open:
            raise RuntimeError("串口未打开")
        self.last_command_hex = hex_bytes(command)
        self.ser.write(command)
        self.ser.flush()

    def read_frame(self, timeout: float = 1.0) -> bytes:
        if self.simulate:
            return b""
        if self.ser is None or not self.ser.is_open:
            raise RuntimeError("串口未打开")

        old_timeout = self.ser.timeout
        self.ser.timeout = timeout
        try:
            frame = self.ser.read(12)
            if frame:
                self.last_response_hex = hex_bytes(frame)
            return frame
        finally:
            self.ser.timeout = old_timeout

    def read_frame_matching(self, expected_function_code: int, expected_axis: int | None = None, timeout: float = 2.0) -> bytes:
        """在 timeout 时间内循环读取 12 字节帧，做基本校验并匹配功能码与轴。

        返回匹配的原始帧 bytes，超时返回 b""。校验失败不会抛出，而是记录 last_error 并继续读。
        其他非匹配的帧会更新 last_response_hex 但不会返回。
        """
        if self.simulate:
            return b""
        if self.ser is None or not self.ser.is_open:
            self.last_error = "串口未打开"
            return b""

        end_time = time.time() + timeout
        while time.time() < end_time:
            try:
                frame = self.read_frame(timeout=min(0.2, max(0.03, end_time - time.time())))
            except Exception as exc:
                self.last_error = f"读帧异常：{exc}"
                time.sleep(0.02)
                continue

            if not frame:
                # no data this iteration
                time.sleep(0.01)
                continue

            # 基本长度与头尾校验
            if len(frame) != 12:
                self.last_error = f"无效帧长度 {len(frame)}：{hex_bytes(frame)}"
                self.last_response_hex = hex_bytes(frame)
                continue
            if frame[0] != 0xA3:
                self.last_error = f"无效帧头 {frame[0]:02X}"
                self.last_response_hex = hex_bytes(frame)
                continue
            if frame[-2:] != b"\x0D\x0A":
                self.last_error = f"无效帧尾 {hex_bytes(frame[-2:])}"
                self.last_response_hex = hex_bytes(frame)
                continue

            try:
                calc = checksum(frame[:9])
                if calc != frame[9]:
                    self.last_error = f"校验和错误 calc={calc:02X} recv={frame[9]:02X}"
                    self.last_response_hex = hex_bytes(frame)
                    continue
            except Exception as exc:
                self.last_error = f"校验和计算异常：{exc}"
                self.last_response_hex = hex_bytes(frame)
                continue

            # 合法帧：更新最近反馈
            self.last_response_hex = hex_bytes(frame)

            func = frame[1]
            axis = frame[2]
            if func == expected_function_code and (expected_axis is None or axis == expected_axis):
                return frame

            # 不是我们等待的功能码，继续循环（但记录）
            time.sleep(0.005)

        return b""
    def send_command(
        self,
        command: bytes,
        expect_response: bool = False,
        timeout: float = 1.0,
        clear_input: bool = True,
    ) -> bytes | None:
        if self.simulate:
            self.last_command_hex = hex_bytes(command)
            self.last_response_hex = "SIMULATE"
            return b"" if expect_response else None

        if self.ser is None or not self.ser.is_open:
            raise RuntimeError("串口未打开")

        with self.serial_lock:
            if clear_input:
                self.ser.reset_input_buffer()
            self.write(command)
            self.last_response_hex = ""
            if expect_response:
                time.sleep(0.04)
                return self.read_frame(timeout=timeout)
            return None

    def test_connection(self) -> bool:
        if self.simulate:
            return True
        expected = bytes.fromhex("A3 AA 00 00 00 00 00 00 00 4D 0D 0A")
        response = self.send_command(make_test_connection_command(), expect_response=True, timeout=1.0)
        return response == expected

    def _update_sim_positions(self):
        with self.state_lock:
            for axis in ("X", "Y", "Z"):
                value = self._sim_pos[axis]
                sign = "positive" if value >= 0 else "negative"
                self.latest_positions[axis] = PositionStatus(
                    axis=axis,
                    is_running=False,
                    sign=sign,
                    pulses=abs(value),
                    raw_hex="SIMULATE",
                )
            self.latest_io_status = IOStatus([], [], [], [], "SIMULATE")

    def read_position(self, axis: int, timeout: float = 0.5) -> PositionStatus:
        if self.simulate:
            self._update_sim_positions()
            axis_name = AXIS_VALUE_TO_NAME.get(axis, "X")
            pos = self.latest_positions[axis_name]
            if pos is None:
                raise RuntimeError("模拟位置为空")
            return pos

        response = self.send_command(make_read_position_command(axis), expect_response=True, timeout=timeout)
        if not response:
            raise RuntimeError("未收到位置反馈")
        return parse_position_response(response)

    def read_all_positions(self) -> dict[str, PositionStatus]:
        result = {}
        for axis_name, axis_value in AXIS_NAME_TO_VALUE.items():
            result[axis_name] = self.read_position(axis_value, timeout=0.5)
        with self.state_lock:
            self.latest_positions.update(result)
        return result

    def read_io(self, timeout: float = 0.5) -> IOStatus:
        if self.simulate:
            self._update_sim_positions()
            assert self.latest_io_status is not None
            return self.latest_io_status

        response = self.send_command(make_read_io_command(), expect_response=True, timeout=timeout)
        if not response:
            raise RuntimeError("未收到 IO 反馈")
        status = parse_io_response(response)
        with self.state_lock:
            self.latest_io_status = status
        return status

    def refresh_status(self) -> None:
        # 如果正在运动，避免后台线程读走到位（B5）或位置反馈。
        with self.state_lock:
            if self.motion_busy:
                return

        try:
            self.read_all_positions()
            try:
                self.read_io(timeout=0.35)
            except Exception:
                pass
            with self.state_lock:
                self.last_error = ""
        except Exception as exc:
            with self.state_lock:
                self.last_error = f"状态刷新失败：{exc}"

    def stop_all(self) -> None:
        self._stop_requested = True
        with self.state_lock:
            self.motion_busy = False
        try:
            self.send_command(make_stop_command(Axis.ALL, StopMode.DECELERATE), expect_response=False)
        except Exception as exc:
            with self.state_lock:
                self.last_error = f"停止失败：{exc}"

    def emergency_stop_all(self) -> None:
        self._stop_requested = True
        with self.state_lock:
            self.motion_busy = False
        try:
            self.send_command(make_stop_command(Axis.ALL, StopMode.EMERGENCY), expect_response=False)
        except Exception as exc:
            with self.state_lock:
                self.last_error = f"急停失败：{exc}"

    def _guard_before_motion(self):
        if not CHECK_IO_BEFORE_EACH_MOVE:
            return
        io_status = self.read_io(timeout=0.4)
        if io_status.limit_active_bits:
            msg = f"检测到限位 bit 有效：{io_status.limit_active_bits}，原始 IO：{io_status.raw_hex}"
            if BLOCK_MOTION_IF_ANY_LIMIT_ACTIVE:
                raise RuntimeError(msg + "，已阻止运动。")
            with self.state_lock:
                self.last_error = msg

    def _apply_sim_move(self, axis: int, direction: int, pulses: int) -> None:
        axis_name = AXIS_VALUE_TO_NAME.get(axis, "X")
        delta = pulses if direction == Direction.POSITIVE else -pulses
        self._sim_pos[axis_name] += delta
        time.sleep(min(0.25, 0.02 + pulses / 5000.0))
        self._update_sim_positions()

    def move_relative_sync(
        self,
        axis: int,
        direction: int,
        pulses: int,
        speed_percent: int,
        timeout: float = MOVE_DONE_TIMEOUT,
    ) -> str:
        if pulses <= 0:
            return "pulses <= 0，未移动。"

        with self.state_lock:
            if self.motion_busy:
                raise RuntimeError("上一个移动尚未完成。")
            self.motion_busy = True
            self._stop_requested = False

        try:
            self._guard_before_motion()

            if self.simulate:
                self._apply_sim_move(axis, direction, pulses)
                return "模拟移动完成"

            command = make_move_relative_command(axis, direction, pulses, speed_percent)
            self.send_command(command, expect_response=False)
            axis_name = AXIS_VALUE_TO_NAME.get(axis, "X")

            # 优先等待设备的到位反馈（功能码 B5）
            frame = self.read_frame_matching(FunctionCode.MOVE_DONE, expected_axis=axis, timeout=timeout)
            if frame:
                try:
                    pos = self.read_position(axis, timeout=0.4)
                    with self.state_lock:
                        self.latest_positions[axis_name] = pos
                except Exception:
                    pass
                # 运动完成后再刷新一次状态以保证 UI 更新
                try:
                    self.refresh_status()
                except Exception:
                    pass
                return f"收到到位反馈：{hex_bytes(frame)}"

            # 若未收到 B5，再退回到轮询位置的方法判断是否停止
            end_time = time.time() + timeout
            while time.time() < end_time:
                if self._stop_requested:
                    return "收到停止请求，运动中断。"
                try:
                    pos = self.read_position(axis, timeout=0.25)
                    with self.state_lock:
                        self.latest_positions[axis_name] = pos
                    if not pos.is_running:
                        try:
                            self.refresh_status()
                        except Exception:
                            pass
                        return f"轮询确认停止，{axis_name}={pos.signed_pulses} pulses"
                except Exception:
                    pass
                time.sleep(0.04)

            # 超时未确认到位，发送停止
            self.stop_all()
            return "等待到位反馈超时，已发送停止命令。"

        finally:
            with self.state_lock:
                self.motion_busy = False

    def move_relative_async(
        self,
        axis: int,
        direction: int,
        pulses: int,
        speed_percent: int,
        callback=None,
    ) -> None:
        def worker():
            try:
                msg = self.move_relative_sync(axis, direction, pulses, speed_percent)
            except Exception as exc:
                msg = f"运动失败：{exc}"
                with self.state_lock:
                    self.last_error = msg
            if callback:
                callback(msg)

        threading.Thread(target=worker, daemon=True).start()


# ============================================================
# Camera manager
# ============================================================

class CameraManager:
    def __init__(self, camera_index: int = 0):
        self.camera_index = camera_index
        self.cap: cv2.VideoCapture | None = None
        self.lock = threading.RLock()
        self.name = f"OpenCV camera {camera_index}"
        self.last_error = ""

    def open(self, camera_index: int | None = None) -> None:
        with self.lock:
            if camera_index is not None:
                self.camera_index = camera_index
            self.close()
            cap = cv2.VideoCapture(self.camera_index, OPENCV_API)
            if not cap.isOpened() and OPENCV_API != cv2.CAP_ANY:
                cap.release()
                cap = cv2.VideoCapture(self.camera_index, cv2.CAP_ANY)
            if not cap.isOpened():
                raise RuntimeError(f"无法打开摄像头 index {self.camera_index}")
            # 读几帧让曝光/缓存稳定。
            for _ in range(5):
                cap.read()
            self.cap = cap
            self.name = f"OpenCV camera {self.camera_index}"
            self.last_error = ""

    def close(self) -> None:
        if self.cap is not None:
            try:
                self.cap.release()
            except Exception:
                pass
            self.cap = None

    def capture_frame(self) -> np.ndarray:
        with self.lock:
            if self.cap is None or not self.cap.isOpened():
                raise RuntimeError("摄像头未打开")
            ret, frame = self.cap.read()
            if not ret or frame is None:
                raise RuntimeError("读取摄像头帧失败")
            return frame


def list_serial_ports() -> list[tuple[str, str, str]]:
    result = []
    for p in serial.tools.list_ports.comports():
        result.append((p.device, p.description, p.hwid))
    return result


def probe_camera_indices(max_index: int = 8) -> list[int]:
    found = []
    for idx in range(max_index):
        cap = cv2.VideoCapture(idx, OPENCV_API)
        if not cap.isOpened() and OPENCV_API != cv2.CAP_ANY:
            cap.release()
            cap = cv2.VideoCapture(idx, cv2.CAP_ANY)
        if cap.isOpened():
            ret, _frame = cap.read()
            if ret:
                found.append(idx)
        cap.release()
    return found


# ============================================================
# ROI and focus analysis
# ============================================================

ROI = tuple[int, int, int, int]


def valid_roi(roi) -> bool:
    if roi is None:
        return False
    if not isinstance(roi, (tuple, list)) or len(roi) != 4:
        return False
    try:
        _x, _y, w, h = roi
        return float(w) > 5 and float(h) > 5
    except Exception:
        return False


def normalize_rois(rois) -> list[ROI]:
    if rois is None:
        return []
    if valid_roi(rois):
        x, y, w, h = rois
        return [(int(x), int(y), int(w), int(h))]
    if not isinstance(rois, (tuple, list)):
        return []
    clean = []
    for roi in rois:
        if valid_roi(roi):
            x, y, w, h = roi
            clean.append((int(x), int(y), int(w), int(h)))
    return clean


def crop_roi(frame: np.ndarray, roi) -> np.ndarray:
    if not valid_roi(roi):
        return frame
    x, y, w, h = roi
    frame_h, frame_w = frame.shape[:2]
    x0 = max(0, min(int(x), frame_w - 1))
    y0 = max(0, min(int(y), frame_h - 1))
    x1 = max(x0 + 1, min(int(x + w), frame_w))
    y1 = max(y0 + 1, min(int(y + h), frame_h))
    return frame[y0:y1, x0:x1]


def resize_for_display(frame: np.ndarray, width: int = CAMERA_DISPLAY_WIDTH) -> np.ndarray:
    h, w = frame.shape[:2]
    if w <= 0 or h <= 0:
        return frame.copy()
    scale = width / w
    return cv2.resize(frame, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)


def generate_candidate_rois(frame: np.ndarray) -> list[ROI]:
    frame_h, frame_w = frame.shape[:2]
    box_w = max(32, int(frame_w * AUTO_ROI_BOX_WIDTH_FRACTION))
    box_h = max(32, int(frame_h * AUTO_ROI_BOX_HEIGHT_FRACTION))
    margin_x = int(frame_w * AUTO_ROI_MARGIN_FRACTION)
    margin_y = int(frame_h * AUTO_ROI_MARGIN_FRACTION)

    x_min = margin_x + box_w // 2
    x_max = frame_w - margin_x - box_w // 2
    y_min = margin_y + box_h // 2
    y_max = frame_h - margin_y - box_h // 2

    if x_max <= x_min or y_max <= y_min:
        return [(0, 0, frame_w, frame_h)]

    xs = np.linspace(x_min, x_max, AUTO_ROI_GRID_COLS)
    ys = np.linspace(y_min, y_max, AUTO_ROI_GRID_ROWS)

    rois = []
    for cy in ys:
        for cx in xs:
            x = int(round(cx - box_w / 2))
            y = int(round(cy - box_h / 2))
            x = max(0, min(x, frame_w - box_w))
            y = max(0, min(y, frame_h - box_h))
            rois.append((x, y, box_w, box_h))
    return rois


def roi_iou(a: ROI, b: ROI) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ax2, ay2 = ax + aw, ay + ah
    bx2, by2 = bx + bw, by + bh
    inter_x1 = max(ax, bx)
    inter_y1 = max(ay, by)
    inter_x2 = min(ax2, bx2)
    inter_y2 = min(ay2, by2)
    inter_w = max(0, inter_x2 - inter_x1)
    inter_h = max(0, inter_y2 - inter_y1)
    inter_area = inter_w * inter_h
    union = aw * ah + bw * bh - inter_area
    if union <= 0:
        return 0.0
    return inter_area / union


def roi_quality(frame: np.ndarray, roi: ROI) -> dict:
    target = crop_roi(frame, roi)
    gray = cv2.cvtColor(target, cv2.COLOR_BGR2GRAY)
    p5, p95 = np.percentile(gray, [5, 95])
    contrast = float(p95 - p5)
    std = float(np.std(gray))
    mean = float(np.mean(gray))
    saturation = float(np.mean(target >= 250))
    edges = cv2.Canny(cv2.GaussianBlur(gray, (3, 3), 0), 50, 150)
    edge_density = float(np.mean(edges > 0))
    lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    usable = (
        MIN_ROI_MEAN_BRIGHTNESS <= mean <= MAX_ROI_MEAN_BRIGHTNESS
        and saturation <= AUTO_ROI_MAX_SATURATION
        and contrast >= AUTO_ROI_MIN_CONTRAST
    )

    quality = contrast + 0.5 * std + 800.0 * edge_density + 0.02 * lap_var
    if not usable:
        quality *= 0.35

    return {
        "roi": roi,
        "usable": usable,
        "quality": float(quality),
        "contrast": contrast,
        "std": std,
        "mean": mean,
        "saturation": saturation,
        "edge_density": edge_density,
        "lap_var": lap_var,
    }


def auto_select_rois(frame: np.ndarray, roi_count: int = AUTO_ROI_COUNT) -> list[ROI]:
    candidates = generate_candidate_rois(frame)
    scored = [roi_quality(frame, roi) for roi in candidates]
    scored = sorted(scored, key=lambda item: item["quality"], reverse=True)

    usable = [item for item in scored if item["usable"]]
    pool = usable if len(usable) >= max(1, roi_count // 2) else scored

    selected: list[ROI] = []

    def add_from(pool_items, max_iou: float):
        for item in pool_items:
            roi = item["roi"]
            if roi in selected:
                continue
            if any(roi_iou(roi, existing) > max_iou for existing in selected):
                continue
            selected.append(roi)
            if len(selected) >= roi_count:
                return

    add_from(pool, AUTO_ROI_MAX_OVERLAP_IOU)
    if len(selected) < roi_count:
        add_from(scored, AUTO_ROI_MAX_OVERLAP_IOU)
    if len(selected) < roi_count:
        add_from(scored, 0.45)
    if len(selected) < roi_count:
        for item in scored:
            roi = item["roi"]
            if roi not in selected:
                selected.append(roi)
            if len(selected) >= roi_count:
                break
    return selected


def focus_features_for_roi(frame: np.ndarray, roi) -> dict:
    target = crop_roi(frame, roi)
    gray = cv2.cvtColor(target, cv2.COLOR_BGR2GRAY)

    lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    gx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_64F, 0, 1, ksize=3)
    tenengrad = float(np.mean(gx * gx + gy * gy))

    p5, p95 = np.percentile(gray, [5, 95])
    contrast = float(p95 - p5)
    mean = float(np.mean(gray))
    saturation = float(np.mean(target >= 250))

    brightness_ok = MIN_ROI_MEAN_BRIGHTNESS <= mean <= MAX_ROI_MEAN_BRIGHTNESS
    saturation_ok = saturation <= MAX_SATURATION_FRACTION

    # 组合清晰度 index：
    # - Laplacian variance 对边缘锐度敏感，是主指标。
    # - Tenengrad 对梯度能量敏感，作为辅助指标。
    # - contrast 作为局部明暗差辅助指标。
    # - 过暗/过曝/饱和会惩罚，避免噪声或过曝边缘误判。
    # 这个 index 没有绝对物理单位，只用于同一次自动对焦扫描中的相对比较：越高越清晰。
    contrast_factor = max(0.25, min(1.4, contrast / 45.0))
    brightness_penalty = 1.0 if brightness_ok else 0.45
    saturation_penalty = max(0.20, 1.0 - 1.8 * max(0.0, saturation - 0.05)) if saturation_ok else 0.35

    index = (0.72 * lap_var + 0.018 * tenengrad + 1.8 * contrast) * contrast_factor
    index *= brightness_penalty * saturation_penalty

    return {
        "index": float(index),
        "lap_var": lap_var,
        "tenengrad": tenengrad,
        "contrast": contrast,
        "mean": mean,
        "saturation": saturation,
        "brightness_ok": brightness_ok,
        "saturation_ok": saturation_ok,
    }


def calculate_focus_index(frame: np.ndarray, rois) -> dict:
    roi_list = normalize_rois(rois)
    if not roi_list:
        roi_list = [None]

    metrics = [focus_features_for_roi(frame, roi) for roi in roi_list]
    indices = np.array([m["index"] for m in metrics], dtype=np.float64)

    # 多 ROI 用中位数，抗单个 ROI 抖动/灰尘/过曝。
    index = float(np.median(indices))
    mean_brightness = float(np.median([m["mean"] for m in metrics]))
    saturation = float(np.median([m["saturation"] for m in metrics]))
    contrast = float(np.median([m["contrast"] for m in metrics]))

    return {
        "index": index,
        "mean": mean_brightness,
        "saturation": saturation,
        "contrast": contrast,
        "roi_count": len(roi_list) if roi_list != [None] else 0,
    }


def robust_representative(values: list[float]) -> tuple[float, float]:
    """
    返回一段采样的代表值和离散程度。

    为了抗画面抖动/偶发尖峰：
    - 先用 20%~80% 分位截尾，去掉极端波动；
    - 再取截尾均值作为代表值；
    - 用 IQR 估计抖动程度。
    """
    if not values:
        return 0.0, 0.0
    arr = np.array(values, dtype=np.float64)
    if len(arr) < 5:
        return float(np.median(arr)), float(np.std(arr))
    q20, q80 = np.percentile(arr, [20, 80])
    trimmed = arr[(arr >= q20) & (arr <= q80)]
    if len(trimmed) == 0:
        trimmed = arr
    representative = float(np.mean(trimmed))
    q25, q75 = np.percentile(arr, [25, 75])
    iqr = float(q75 - q25)
    return representative, iqr


# ============================================================
# Startup dialog
# ============================================================

class StartupDialog(tk.Toplevel):
    def __init__(self, master):
        super().__init__(master)
        self.title("选择设备接口")
        self.resizable(False, False)
        self.result = None

        self.port_var = tk.StringVar()
        self.camera_var = tk.StringVar(value="0")
        self.simulate_stage_var = tk.BooleanVar(value=False)

        main = ttk.Frame(self, padding=16)
        main.grid(row=0, column=0, sticky="nsew")

        ttk.Label(main, text="电机控制串口：").grid(row=0, column=0, sticky="w")
        self.port_combo = ttk.Combobox(main, textvariable=self.port_var, width=52, state="readonly")
        self.port_combo.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(4, 8))

        ttk.Checkbutton(main, text="无硬件测试：模拟电机", variable=self.simulate_stage_var, command=self._on_sim_toggle).grid(
            row=2, column=0, sticky="w", pady=(0, 10)
        )

        ttk.Label(main, text="摄像头编号：").grid(row=3, column=0, sticky="w")
        self.camera_combo = ttk.Combobox(main, textvariable=self.camera_var, width=16)
        self.camera_combo.grid(row=4, column=0, sticky="w", pady=(4, 8))

        btns = ttk.Frame(main)
        btns.grid(row=5, column=0, columnspan=2, sticky="ew", pady=(8, 0))
        ttk.Button(btns, text="刷新串口", command=self.refresh_ports).pack(side="left")
        ttk.Button(btns, text="扫描摄像头", command=self.refresh_cameras).pack(side="left", padx=6)
        ttk.Button(btns, text="开始", command=self.ok).pack(side="right")
        ttk.Button(btns, text="取消", command=self.cancel).pack(side="right", padx=6)

        self.refresh_ports()
        self.refresh_cameras(quick=True)

        self.protocol("WM_DELETE_WINDOW", self.cancel)
        self.transient(master)
        self.grab_set()
        self.wait_visibility()
        self.focus()

    def refresh_ports(self):
        ports = list_serial_ports()
        items = [f"{device} | {desc}" for device, desc, _hwid in ports]
        if not items:
            items = ["未检测到串口"]
        self.port_combo["values"] = items
        self.port_combo.current(0)

    def refresh_cameras(self, quick=False):
        if quick:
            values = ["0", "1", "2", "3"]
        else:
            found = probe_camera_indices(max_index=8)
            values = [str(i) for i in found] if found else ["0", "1", "2", "3"]
        self.camera_combo["values"] = values
        if self.camera_var.get() not in values:
            self.camera_var.set(values[0])

    def _on_sim_toggle(self):
        if self.simulate_stage_var.get():
            self.port_var.set("SIMULATE")
        else:
            self.refresh_ports()

    def ok(self):
        simulate = self.simulate_stage_var.get()
        port_text = self.port_var.get().strip()
        if not simulate:
            if not port_text or port_text == "未检测到串口":
                messagebox.showerror("错误", "请选择有效串口，或勾选模拟电机。")
                return
            port = port_text.split("|")[0].strip()
        else:
            port = "SIMULATE"

        try:
            camera_index = int(self.camera_var.get().strip())
        except ValueError:
            messagebox.showerror("错误", "摄像头编号必须是整数，例如 0、1、2。")
            return

        self.result = {
            "port": port,
            "simulate_stage": simulate,
            "camera_index": camera_index,
        }
        self.destroy()

    def cancel(self):
        self.result = None
        self.destroy()


# ============================================================
# GUI application
# ============================================================

class ProbeStationApp:
    def __init__(self, root: tk.Tk, stage: StageController, camera: CameraManager):
        self.root = root
        self.stage = stage
        self.camera = camera

        self.root.title("自动化探针台：手动控制 + 自动对焦")
        self.root.geometry("1320x860")
        self.root.minsize(1180, 760)

        self.current_step = tk.IntVar(value=DEFAULT_STEP_PULSES)
        self.current_speed = tk.IntVar(value=DEFAULT_SPEED_PERCENT)
        self.scan_range = tk.IntVar(value=80)
        self.scan_step = tk.IntVar(value=10)
        self.settle_seconds = tk.DoubleVar(value=DEFAULT_SETTLE_SECONDS)
        self.sample_seconds = tk.DoubleVar(value=DEFAULT_SAMPLE_SECONDS)
        self.autofocus_mode = tk.StringVar(value="Auto")
        self.camera_index_var = tk.StringVar(value=str(camera.camera_index))

        self.origin = {"X": 0, "Y": 0, "Z": 0}
        self.rois: list[ROI] = []
        self.live_scores = deque(maxlen=LIVE_FOCUS_HISTORY)
        self.live_score_lock = threading.RLock()
        self.latest_focus_info = {"index": 0.0, "mean": 0.0, "saturation": 0.0, "contrast": 0.0, "roi_count": 0}
        self.af_points = deque(maxlen=AF_HISTORY_MAX_POINTS)  # list of (z_offset, focus, iqr)
        self.af_points_lock = threading.RLock()

        self.photo_image = None
        self.status_message = tk.StringVar(value="准备就绪。建议先用小步长、低速度测试。")
        self.stage_status = tk.StringVar(value="Stage: -")
        self.focus_status = tk.StringVar(value="Focus index: -")
        self.io_status = tk.StringVar(value="IO: -")
        self.command_status = tk.StringVar(value="最近命令/反馈：-")
        self.af_status = tk.StringVar(value="自动对焦：未运行")

        self._closing = False
        self._autofocus_running = False
        self._autofocus_stop_event = threading.Event()
        self._status_thread_stop = threading.Event()
        self.manual_focus_assist_active = False
        self.manual_focus_best_abs: int | None = None
        self.manual_focus_best_index = 0.0
        self.manual_focus_best_iqr = 0.0
        self.manual_focus_assist_status = tk.StringVar(value="Manual Focus Assist: 未启用")

        self._build_ui()
        self._bind_keys()

        self._start_stage_status_thread()
        self._schedule_camera_update()
        self._schedule_gui_status_update()

    # ---------------- UI construction ----------------

    def _build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.columnconfigure(1, weight=0)
        self.root.rowconfigure(0, weight=1)

        left = ttk.Frame(self.root, padding=8)
        left.grid(row=0, column=0, sticky="nsew")
        left.rowconfigure(0, weight=1)
        left.columnconfigure(0, weight=1)

        right = ttk.Frame(self.root, padding=8)
        right.grid(row=0, column=1, sticky="ns")

        # Camera canvas
        self.image_label = ttk.Label(left, text="相机画面加载中...", anchor="center")
        self.image_label.grid(row=0, column=0, sticky="nsew")

        bottom_left = ttk.Frame(left)
        bottom_left.grid(row=1, column=0, sticky="ew", pady=(8, 0))
        bottom_left.columnconfigure(0, weight=1)

        ttk.Label(bottom_left, textvariable=self.status_message, foreground="blue").grid(row=0, column=0, sticky="w")

        # Right controls
        self._build_stage_panel(right).grid(row=0, column=0, sticky="ew", pady=(0, 8))
        self._build_autofocus_panel(right).grid(row=1, column=0, sticky="ew", pady=(0, 8))
        self._build_camera_panel(right).grid(row=2, column=0, sticky="ew", pady=(0, 8))
        self._build_plot_panel(right).grid(row=3, column=0, sticky="ew", pady=(0, 8))
        self._build_status_panel(right).grid(row=4, column=0, sticky="ew", pady=(0, 8))

        emergency = ttk.Button(
            right,
            text="软件急停 E / Esc，不能替代物理急停",
            command=self.emergency_stop,
        )
        emergency.grid(row=5, column=0, sticky="ew", pady=(8, 0), ipady=8)

        hint = (
            "手动/自动切换：\n"
            "1. 平时用 WASD / F R 或按钮手动移动。\n"
            "2. 移到目标点后点“设为原点”。\n"
            "3. 点“开始自动对焦”后，程序只扫描 Z 轴。\n"
            "4. 自动对焦中可按 Stop AF、E、Esc 急停。\n"
            "5. X 轴已做方向反转。"
        )
        ttk.Label(right, text=hint, justify="left", foreground="#444").grid(row=6, column=0, sticky="ew", pady=(12, 0))

    def _build_stage_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="手动三轴控制")

        settings = ttk.Frame(frame)
        settings.grid(row=0, column=0, columnspan=3, sticky="ew", padx=8, pady=6)
        ttk.Label(settings, text="步长 pulses").grid(row=0, column=0, sticky="w")
        ttk.Entry(settings, textvariable=self.current_step, width=8).grid(row=0, column=1, padx=(4, 12))
        ttk.Label(settings, text="速度 %").grid(row=0, column=2, sticky="w")
        ttk.Entry(settings, textvariable=self.current_speed, width=8).grid(row=0, column=3, padx=(4, 12))
        ttk.Button(settings, text="设当前位置为原点", command=self.set_current_as_origin).grid(row=0, column=4, padx=(8, 0))

        # Movement buttons layout
        btns = ttk.Frame(frame)
        btns.grid(row=1, column=0, columnspan=3, padx=8, pady=8)

        ttk.Button(btns, text="Y+  W", command=lambda: self.manual_move("Y", +1)).grid(row=0, column=1, padx=4, pady=4, ipadx=12)
        ttk.Button(btns, text="X-  A", command=lambda: self.manual_move("X", -1)).grid(row=1, column=0, padx=4, pady=4, ipadx=12)
        ttk.Button(btns, text="停止 Space", command=self.stop_motion).grid(row=1, column=1, padx=4, pady=4, ipadx=12)
        ttk.Button(btns, text="X+  D", command=lambda: self.manual_move("X", +1)).grid(row=1, column=2, padx=4, pady=4, ipadx=12)
        ttk.Button(btns, text="Y-  S", command=lambda: self.manual_move("Y", -1)).grid(row=2, column=1, padx=4, pady=4, ipadx=12)

        zframe = ttk.Frame(frame)
        zframe.grid(row=2, column=0, columnspan=3, sticky="ew", padx=8, pady=(0, 8))
        ttk.Button(zframe, text="Z+  R", command=lambda: self.manual_move("Z", +1)).pack(side="left", expand=True, fill="x", padx=(0, 4))
        ttk.Button(zframe, text="Z-  F", command=lambda: self.manual_move("Z", -1)).pack(side="left", expand=True, fill="x", padx=(4, 0))

        return frame

    def _build_autofocus_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="Z 轴自动对焦")
        params = ttk.Frame(frame)
        params.grid(row=0, column=0, sticky="ew", padx=8, pady=6)

        ttk.Label(params, text="扫描半宽").grid(row=0, column=0, sticky="w")
        ttk.Entry(params, textvariable=self.scan_range, width=7).grid(row=0, column=1, padx=(4, 10))
        ttk.Label(params, text="步距").grid(row=0, column=2, sticky="w")
        ttk.Entry(params, textvariable=self.scan_step, width=7).grid(row=0, column=3, padx=(4, 10))

        ttk.Label(params, text="停稳 s").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(params, textvariable=self.settle_seconds, width=7).grid(row=1, column=1, padx=(4, 10), pady=(6, 0))
        ttk.Label(params, text="采样 s").grid(row=1, column=2, sticky="w", pady=(6, 0))
        ttk.Entry(params, textvariable=self.sample_seconds, width=7).grid(row=1, column=3, padx=(4, 10), pady=(6, 0))

        ttk.Label(params, text="AF 模式").grid(row=2, column=0, sticky="w", pady=(6, 0))
        self.af_mode_combo = ttk.Combobox(
            params,
            textvariable=self.autofocus_mode,
            values=["Auto", "Conservative Full Scan", "Fast Stable AF"],
            width=22,
            state="readonly",
        )
        self.af_mode_combo.grid(row=2, column=1, columnspan=3, sticky="w", padx=(4, 10), pady=(6, 0))

        buttons = ttk.Frame(frame)
        buttons.grid(row=1, column=0, sticky="ew", padx=8, pady=(0, 8))
        ttk.Button(buttons, text="开始自动对焦", command=self.start_autofocus).pack(side="left", expand=True, fill="x", padx=(0, 4))
        ttk.Button(buttons, text="停止 AF", command=self.stop_autofocus).pack(side="left", expand=True, fill="x", padx=(4, 0))

        ttk.Label(frame, textvariable=self.af_status, foreground="#6A3D9A").grid(row=2, column=0, sticky="w", padx=8, pady=(0, 8))
        return frame

    def _build_camera_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="相机")
        inner = ttk.Frame(frame)
        inner.grid(row=0, column=0, sticky="ew", padx=8, pady=6)
        ttk.Label(inner, text="Camera index").grid(row=0, column=0, sticky="w")
        self.camera_combo = ttk.Combobox(inner, textvariable=self.camera_index_var, width=8)
        self.camera_combo["values"] = ["0", "1", "2", "3", "4", "5"]
        self.camera_combo.grid(row=0, column=1, padx=(4, 8))
        ttk.Button(inner, text="切换摄像头", command=self.switch_camera).grid(row=0, column=2, padx=(0, 8))
        ttk.Button(inner, text="重新选择 ROI", command=self.reset_rois).grid(row=0, column=3)

        assist = ttk.Frame(frame)
        assist.grid(row=1, column=0, sticky="ew", padx=8, pady=(4, 8))
        ttk.Button(assist, text="Start Manual Focus Assist", command=self.start_manual_focus_assist).pack(side="left", expand=True, fill="x", padx=(0, 4))
        ttk.Button(assist, text="Stop Manual Focus Assist", command=self.stop_manual_focus_assist).pack(side="left", expand=True, fill="x", padx=(4, 4))
        ttk.Button(assist, text="Go To Best Z", command=self.go_to_best_z).pack(side="left", expand=True, fill="x", padx=(4, 0))
        ttk.Label(frame, textvariable=self.manual_focus_assist_status, foreground="#555").grid(row=2, column=0, sticky="w", padx=8, pady=(0, 4))
        return frame

    def _build_plot_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="清晰度曲线")
        ttk.Label(frame, text="实时 focus index").grid(row=0, column=0, sticky="w", padx=8, pady=(4, 0))
        self.live_plot = tk.Canvas(frame, width=460, height=145, bg="white", highlightthickness=1, highlightbackground="#ccc")
        self.live_plot.grid(row=1, column=0, padx=8, pady=(2, 8))
        ttk.Label(frame, text="自动对焦散点：Z offset vs sampled focus index").grid(row=2, column=0, sticky="w", padx=8, pady=(4, 0))
        self.af_plot = tk.Canvas(frame, width=460, height=170, bg="white", highlightthickness=1, highlightbackground="#ccc")
        self.af_plot.grid(row=3, column=0, padx=8, pady=(2, 8))
        return frame

    def _build_status_panel(self, parent):
        frame = ttk.LabelFrame(parent, text="状态")
        labels = [self.stage_status, self.focus_status, self.io_status, self.command_status]
        for i, var in enumerate(labels):
            ttk.Label(frame, textvariable=var, wraplength=460, justify="left").grid(row=i, column=0, sticky="w", padx=8, pady=3)
        return frame

    def _bind_keys(self):
        self.root.bind("<KeyPress-a>", lambda e: self.manual_move("X", -1))
        self.root.bind("<KeyPress-A>", lambda e: self.manual_move("X", -1))
        self.root.bind("<KeyPress-d>", lambda e: self.manual_move("X", +1))
        self.root.bind("<KeyPress-D>", lambda e: self.manual_move("X", +1))
        self.root.bind("<KeyPress-s>", lambda e: self.manual_move("Y", -1))
        self.root.bind("<KeyPress-S>", lambda e: self.manual_move("Y", -1))
        self.root.bind("<KeyPress-w>", lambda e: self.manual_move("Y", +1))
        self.root.bind("<KeyPress-W>", lambda e: self.manual_move("Y", +1))
        self.root.bind("<KeyPress-f>", lambda e: self.manual_move("Z", -1))
        self.root.bind("<KeyPress-F>", lambda e: self.manual_move("Z", -1))
        self.root.bind("<KeyPress-r>", lambda e: self.manual_move("Z", +1))
        self.root.bind("<KeyPress-R>", lambda e: self.manual_move("Z", +1))
        self.root.bind("<space>", lambda e: self.stop_motion())
        self.root.bind("<Escape>", lambda e: self.emergency_stop())
        self.root.bind("<KeyPress-e>", lambda e: self.emergency_stop())
        self.root.bind("<KeyPress-E>", lambda e: self.emergency_stop())

    # ---------------- Stage helpers ----------------

    def _logical_direction_to_controller(self, axis_name: str, logical_sign: int) -> int:
        """
        logical_sign: +1 means GUI/user intended positive direction, -1 negative.
        X 轴按现场观察反转。
        """
        sign = logical_sign
        if axis_name == "X" and INVERT_X_DIRECTION:
            sign *= -1
        return Direction.POSITIVE if sign > 0 else Direction.NEGATIVE

    def _get_step_speed(self) -> tuple[int, int]:
        try:
            step = int(self.current_step.get())
            speed = int(self.current_speed.get())
        except Exception:
            raise ValueError("步长和速度必须是数字")
        step = max(1, step)
        speed = max(1, min(100, speed))
        step, speed = self._clamp_safe_manual_step_speed(step, speed)
        return step, speed

    def manual_move(self, axis_name: str, logical_sign: int):
        if self._autofocus_running:
            self.status_message.set("自动对焦运行中，手动移动已忽略。如需接管，请先停止 AF 或急停。")
            return
        try:
            step, speed = self._get_step_speed()
            axis = AXIS_NAME_TO_VALUE[axis_name]
            direction = self._logical_direction_to_controller(axis_name, logical_sign)
            self.stage.move_relative_async(axis, direction, step, speed, callback=self._motion_done_callback)
            arrow = "+" if logical_sign > 0 else "-"
            self.status_message.set(f"已启动手动移动：{axis_name}{arrow}, step={step}, speed={speed}%")
        except Exception as exc:
            self.status_message.set(f"手动移动失败：{exc}")

    def _motion_done_callback(self, msg: str):
        # Tk 变量必须在主线程更新。
        self.root.after(0, lambda: self.status_message.set(msg))

    def stop_motion(self):
        self.stage.stop_all()
        self.status_message.set("已发送全部轴减速停止。")

    def emergency_stop(self):
        self._autofocus_stop_event.set()
        self.stage.emergency_stop_all()
        self.status_message.set("已发送软件急停。请同时准备使用物理急停。")
        self.af_status.set("自动对焦：已急停/停止")

    def set_current_as_origin(self):
        # 注意：此操作仅在 GUI 内设定用户坐标原点，不会向控制器发送 D3（软件清零）命令。
        # D3 功能已定义但不在 GUI 中默认调用，避免误清零控制器内部位置。
        try:
            positions = self.stage.read_all_positions()
            for axis in ("X", "Y", "Z"):
                self.origin[axis] = positions[axis].signed_pulses
            self.status_message.set(f"已设置当前为用户原点：X={self.origin['X']}, Y={self.origin['Y']}, Z={self.origin['Z']}")
        except Exception as exc:
            self.status_message.set(f"设置原点失败：{exc}")

    def _start_stage_status_thread(self):
        def loop():
            while not self._status_thread_stop.is_set():
                self.stage.refresh_status()
                time.sleep(0.6)

        threading.Thread(target=loop, daemon=True).start()

    # ---------------- Camera / focus loop ----------------

    def switch_camera(self):
        try:
            idx = int(self.camera_index_var.get().strip())
            self.camera.open(idx)
            self.reset_rois()
            self.status_message.set(f"已切换到摄像头 {idx}")
        except Exception as exc:
            self.status_message.set(f"切换摄像头失败：{exc}")

    def reset_rois(self):
        self.rois = []
        with self.live_score_lock:
            self.live_scores.clear()
        self.status_message.set("已清空 ROI，下一帧会自动重新选择。")

    def start_manual_focus_assist(self):
        self.manual_focus_assist_active = True
        self.manual_focus_best_abs = None
        self.manual_focus_best_index = 0.0
        self.manual_focus_best_iqr = 0.0
        self.manual_focus_assist_status.set("Manual Focus Assist: 已启用")
        self.status_message.set("手动对焦辅助已启用。请手动移动 Z 轴，程序将记录最佳点。")

    def stop_manual_focus_assist(self):
        self.manual_focus_assist_active = False
        self.manual_focus_assist_status.set("Manual Focus Assist: 未启用")
        self.status_message.set("手动对焦辅助已停止。")

    def go_to_best_z(self):
        if self.manual_focus_best_abs is None:
            self.status_message.set("未记录到最佳 Z 点。请先启用手动辅助并移动 Z。")
            return
        try:
            zpos = self.stage.latest_positions.get("Z")
            if zpos is None:
                self.status_message.set("当前无法读取 Z 位置。")
                return
            delta = self.manual_focus_best_abs - zpos.signed_pulses
            if delta == 0:
                self.status_message.set("已在最佳 Z 位置。")
                return
            speed = min(5, max(1, int(self.current_speed.get())))
            self.stage.move_relative_async(Axis.Z, Direction.POSITIVE if delta > 0 else Direction.NEGATIVE, abs(delta), speed, callback=self._motion_done_callback)
            self.status_message.set(f"正在移动至最佳 Z={self.manual_focus_best_abs}。")
        except Exception as exc:
            self.status_message.set(f"Go To Best Z 失败：{exc}")

    def _schedule_camera_update(self):
        if self._closing:
            return
        try:
            frame = self.camera.capture_frame()
            if not self.rois:
                self.rois = auto_select_rois(frame, roi_count=AUTO_ROI_COUNT)

            info = calculate_focus_index(frame, self.rois)
            self.latest_focus_info = info
            with self.live_score_lock:
                self.live_scores.append(info["index"])

            if self.manual_focus_assist_active:
                zpos = self.stage.latest_positions.get("Z")
                if zpos is not None:
                    z_abs = zpos.signed_pulses
                    if info["index"] > self.manual_focus_best_index:
                        self.manual_focus_best_index = info["index"]
                        self.manual_focus_best_abs = z_abs
                        self.manual_focus_best_iqr = 0.0
                        self.manual_focus_assist_status.set(
                            f"Manual Focus Assist: best Z={z_abs}, index={info['index']:.1f}"
                        )

            display = self._draw_camera_overlay(frame, info)
            self._update_image_widget(display)
            self._draw_live_plot()
            self._draw_af_plot()
        except Exception as exc:
            self.focus_status.set(f"相机/清晰度错误：{exc}")

        self.root.after(60, self._schedule_camera_update)

    def _draw_camera_overlay(self, frame: np.ndarray, info: dict) -> np.ndarray:
        display = resize_for_display(frame, CAMERA_DISPLAY_WIDTH)
        full_h, full_w = frame.shape[:2]
        disp_h, disp_w = display.shape[:2]
        sx = disp_w / full_w
        sy = disp_h / full_h

        for idx, roi in enumerate(self.rois, start=1):
            x, y, w, h = roi
            p1 = (int(x * sx), int(y * sy))
            p2 = (int((x + w) * sx), int((y + h) * sy))
            cv2.rectangle(display, p1, p2, (0, 255, 255), 2)
            cv2.putText(display, str(idx), (p1[0] + 4, p1[1] + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

        text = f"Focus index: {info['index']:.1f} | ROI: {info['roi_count']} | mean: {info['mean']:.1f} | sat: {info['saturation']:.3f}"
        cv2.rectangle(display, (8, 8), (min(display.shape[1] - 8, 760), 42), (0, 0, 0), -1)
        cv2.putText(display, text, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2, cv2.LINE_AA)
        return display

    def _update_image_widget(self, bgr_image: np.ndarray):
        rgb = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
        h, w = rgb.shape[:2]
        # Tk PhotoImage 支持 PPM 字节，避免额外依赖 Pillow。
        ppm_header = f"P6 {w} {h} 255\n".encode("ascii")
        ppm_data = ppm_header + rgb.tobytes()
        self.photo_image = tk.PhotoImage(data=ppm_data, format="PPM")
        self.image_label.configure(image=self.photo_image, text="")

    # ---------------- Plot helpers ----------------

    def _draw_live_plot(self):
        with self.live_score_lock:
            values = list(self.live_scores)
        self._draw_line_plot(self.live_plot, values, title="Live focus")

    def _draw_line_plot(self, canvas: tk.Canvas, values: list[float], title: str = ""):
        canvas.delete("all")
        w = int(canvas["width"])
        h = int(canvas["height"])
        pad = 24
        canvas.create_rectangle(1, 1, w - 2, h - 2, outline="#ddd")
        if title:
            canvas.create_text(8, 10, text=title, anchor="w", fill="#444")
        if len(values) < 2:
            canvas.create_text(w // 2, h // 2, text="等待数据...", fill="#777")
            return
        vmin = min(values)
        vmax = max(values)
        if abs(vmax - vmin) < 1e-9:
            vmax = vmin + 1.0
        points = []
        for i, v in enumerate(values):
            x = pad + i * (w - 2 * pad) / max(1, len(values) - 1)
            y = h - pad - (v - vmin) / (vmax - vmin) * (h - 2 * pad)
            points.append((x, y))
        for (x1, y1), (x2, y2) in zip(points[:-1], points[1:]):
            canvas.create_line(x1, y1, x2, y2, fill="#1f77b4", width=2)
        canvas.create_text(pad, h - 10, text=f"min {vmin:.1f}", anchor="w", fill="#555")
        canvas.create_text(w - pad, h - 10, text=f"max {vmax:.1f}", anchor="e", fill="#555")

    def _draw_af_plot(self):
        canvas = self.af_plot
        canvas.delete("all")
        w = int(canvas["width"])
        h = int(canvas["height"])
        pad = 32
        canvas.create_rectangle(1, 1, w - 2, h - 2, outline="#ddd")
        canvas.create_text(8, 10, text="AF sampled points", anchor="w", fill="#444")

        with self.af_points_lock:
            points = list(self.af_points)
        if not points:
            canvas.create_text(w // 2, h // 2, text="自动对焦后显示散点", fill="#777")
            return

        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        xmin, xmax = min(xs), max(xs)
        ymin, ymax = min(ys), max(ys)
        if xmin == xmax:
            xmin -= 1
            xmax += 1
        if abs(ymax - ymin) < 1e-9:
            ymax = ymin + 1.0

        def map_x(x):
            return pad + (x - xmin) / (xmax - xmin) * (w - 2 * pad)

        def map_y(y):
            return h - pad - (y - ymin) / (ymax - ymin) * (h - 2 * pad)

        # axes
        canvas.create_line(pad, h - pad, w - pad, h - pad, fill="#aaa")
        canvas.create_line(pad, pad, pad, h - pad, fill="#aaa")

        best_i = int(np.argmax(np.array(ys)))
        for i, (x, y, iqr) in enumerate(points):
            px, py = map_x(x), map_y(y)
            color = "#d62728" if i == best_i else "#2ca02c"
            r = 5 if i == best_i else 4
            canvas.create_oval(px - r, py - r, px + r, py + r, fill=color, outline="")
            # 简单显示 IQR 误差条
            if iqr > 0:
                y1 = map_y(y - iqr / 2)
                y2 = map_y(y + iqr / 2)
                canvas.create_line(px, y1, px, y2, fill="#999")

        canvas.create_text(pad, h - 10, text=f"Z {xmin:.0f}", anchor="w", fill="#555")
        canvas.create_text(w - pad, h - 10, text=f"Z {xmax:.0f}", anchor="e", fill="#555")
        canvas.create_text(w - pad, pad - 10, text=f"best {max(ys):.1f}", anchor="e", fill="#555")

    # ---------------- Status update ----------------

    def _schedule_gui_status_update(self):
        if self._closing:
            return
        with self.stage.state_lock:
            pos = {axis: self.stage.latest_positions.get(axis) for axis in ("X", "Y", "Z")}
            io = self.stage.latest_io_status
            busy = self.stage.motion_busy
            cmd = self.stage.last_command_hex
            resp = self.stage.last_response_hex
            err = self.stage.last_error

        rel = {}
        abspos = {}
        for axis in ("X", "Y", "Z"):
            if pos[axis] is None:
                rel[axis] = None
                abspos[axis] = None
            else:
                abspos[axis] = pos[axis].signed_pulses
                rel[axis] = abspos[axis] - self.origin[axis]

        self.stage_status.set(
            f"坐标 rel pulses: X={rel['X']}, Y={rel['Y']}, Z={rel['Z']} | "
            f"abs: X={abspos['X']}, Y={abspos['Y']}, Z={abspos['Z']} | busy={'YES' if busy else 'NO'}"
        )

        info = self.latest_focus_info
        self.focus_status.set(
            f"Focus index={info['index']:.1f} | contrast={info['contrast']:.1f} | "
            f"mean={info['mean']:.1f} | saturation={info['saturation']:.3f} | ROI={info['roi_count']}"
        )

        if io is None:
            self.io_status.set("IO: 未读取")
        else:
            # 显示原始 limit 16bit 值，便于现场验证 bit 映射；不要据此自动阻挡运动（硬件未确认）
            self.io_status.set(
                f"IO: limit bits={io.limit_active_bits if io.limit_active_bits else 'None'} | "
                f"limit_hex=0x{io.limit_16bit:04X} | "
                f"home={io.home_active_axes if io.home_active_axes else 'None'}"
            )

        extra = f" | error={err}" if err else ""
        self.command_status.set(f"最近命令: {cmd or 'None'} | 最近反馈: {resp or 'None'}{extra}")

        self.root.after(350, self._schedule_gui_status_update)

    def _show_autofocus_confirm(self) -> bool:
        return messagebox.askyesno(
            "确认自动对焦",
            "请确认样品/探针/镜头安全，物理急停可用。\n"
            "第一次测试建议 speed <= 2, scan_range <= 20, scan_step <= 5。\n\n"
            "是否继续？",
        )

    def _clamp_safe_autofocus_parameters(self, scan_range: int, scan_step: int, speed: int) -> tuple[int, int, int]:
        clamped = False
        if SAFE_MODE:
            if speed > SAFE_MAX_SPEED:
                speed = SAFE_MAX_SPEED
                clamped = True
            if scan_range > SAFE_MAX_AUTOFOCUS_RANGE:
                scan_range = SAFE_MAX_AUTOFOCUS_RANGE
                clamped = True
            if scan_step > SAFE_MAX_AUTOFOCUS_STEP:
                scan_step = SAFE_MAX_AUTOFOCUS_STEP
                clamped = True
        if clamped:
            self.status_message.set(
                f"已启用 SAFE_MODE，自动对焦参数被限制为 speed={speed}, range={scan_range}, step={scan_step}。"
            )
        return scan_range, scan_step, speed

    def _clamp_safe_manual_step_speed(self, step: int, speed: int) -> tuple[int, int]:
        if SAFE_MODE:
            if step > SAFE_MAX_MANUAL_STEP:
                step = SAFE_MAX_MANUAL_STEP
            if speed > SAFE_MAX_SPEED:
                speed = SAFE_MAX_SPEED
        return step, speed

    # ---------------- Autofocus ----------------

    def start_autofocus(self):
        if self._autofocus_running:
            self.status_message.set("自动对焦已经在运行。")
            return

        if not self._show_autofocus_confirm():
            self.status_message.set("自动对焦已取消。")
            return

        try:
            scan_range = int(self.scan_range.get())
            scan_step = int(self.scan_step.get())
            speed = int(self.current_speed.get())
            settle = float(self.settle_seconds.get())
            sample = float(self.sample_seconds.get())
        except Exception:
            self.status_message.set("自动对焦参数必须是数字。")
            return

        if scan_range <= 0 or scan_step <= 0:
            self.status_message.set("扫描半宽和步距必须 > 0。")
            return
        if scan_step > scan_range:
            self.status_message.set("步距不应大于扫描半宽。")
            return
        if speed < 1 or speed > 100:
            self.status_message.set("速度必须在 1 到 100 之间。")
            return
        if sample < 0.2:
            self.status_message.set("采样时间过短，建议至少 0.8 秒。")
            return

        scan_range, scan_step, speed = self._clamp_safe_autofocus_parameters(scan_range, scan_step, speed)

        with self.af_points_lock:
            self.af_points.clear()

        self._autofocus_stop_event.clear()
        self._autofocus_running = True
        mode = self.autofocus_mode.get()
        self.af_status.set(f"自动对焦：{mode} 模式开始")
        self.status_message.set("自动对焦开始。请观察设备，异常时立即急停。")

        thread = threading.Thread(
            target=self._autofocus_worker,
            args=(mode, scan_range, scan_step, speed, settle, sample),
            daemon=True,
        )
        thread.start()

    def stop_autofocus(self):
        self._autofocus_stop_event.set()
        self.stage.stop_all()
        self.af_status.set("自动对焦：收到停止请求")
        self.status_message.set("已请求停止自动对焦。")

    def _sample_focus_at_current_z(self, sample_seconds: float, max_camera_failures: int = 10) -> tuple[float, float, int]:
        values: list[float] = []
        failures = 0
        deadline = time.time() + sample_seconds
        while time.time() < deadline:
            if self._autofocus_stop_event.is_set():
                break
            try:
                frame = self.camera.capture_frame()
                if not self.rois:
                    self.rois = auto_select_rois(frame, roi_count=AUTO_ROI_COUNT)
                info = calculate_focus_index(frame, self.rois)
                values.append(float(info["index"]))
                failures = 0
            except Exception:
                failures += 1
                if failures >= max_camera_failures:
                    raise RuntimeError("连续相机读取失败次数过多，采样失败。")
                time.sleep(0.03)
                continue
            time.sleep(0.035)

        if len(values) < MIN_SAMPLE_FRAMES:
            # 尽量不要因为偶发读帧失败直接崩。
            if values:
                representative, iqr = robust_representative(values)
                return representative, iqr, len(values)
            raise RuntimeError("采样帧数太少，请检查相机。")

        representative, iqr = robust_representative(values)
        return representative, iqr, len(values)

    def _move_z_logical_sync(self, logical_delta_pulses: int, speed_percent: int) -> str:
        if logical_delta_pulses == 0:
            return "Z 不移动"
        direction = Direction.POSITIVE if logical_delta_pulses > 0 else Direction.NEGATIVE
        pulses = abs(int(logical_delta_pulses))
        return self.stage.move_relative_sync(Axis.Z, direction, pulses, speed_percent, timeout=MOVE_DONE_TIMEOUT)

    def _autofocus_worker(self, mode: str, scan_range: int, scan_step: int, speed: int, settle: float, sample: float):
        if mode in ("Fast Stable AF", "Auto"):
            self._autofocus_fast_stable_worker(scan_range, scan_step, speed, settle, sample)
        else:
            self._autofocus_full_scan_worker(scan_range, scan_step, speed, settle, sample)

    def _autofocus_fast_stable_worker(self, scan_range: int, scan_step: int, speed: int, settle: float, sample: float):
        coarse_step = scan_step
        fine_step = max(1, int(coarse_step / 2))
        max_range = scan_range
        near_peak_ratio = 0.96
        significant_improve_ratio = 0.03
        significant_drop_ratio = 0.04
        max_bad_direction_steps = 2
        max_total_steps = max(4, int(max_range / max(1, coarse_step)) * 2)

        current_offset = 0
        best_offset = 0
        best_score = -1.0
        best_iqr = 0.0
        sampled_points: list[tuple[int, float, float]] = []

        try:
            try:
                first_frame = self.camera.capture_frame()
                self.rois = auto_select_rois(first_frame, roi_count=AUTO_ROI_COUNT)
            except Exception:
                pass

            self._set_af_status_safe("Fast Stable AF：采样当前位置 baseline")
            time.sleep(max(0.0, settle))
            baseline_score, baseline_iqr, n = self._sample_focus_at_current_z(sample)
            sampled_points.append((0, baseline_score, baseline_iqr))
            with self.af_points_lock:
                self.af_points.append((0, baseline_score, baseline_iqr))
            best_score = baseline_score
            best_offset = 0
            best_iqr = baseline_iqr
            self._set_af_status_safe(f"Fast AF baseline: Z=0, index={baseline_score:.1f}, IQR={baseline_iqr:.1f}")

            if self._autofocus_stop_event.is_set():
                return

            # 探测方向：先 Z+，再 Z-，并回到原点。
            self._set_af_status_safe("Fast Stable AF：探测方向 Z+")
            self._move_z_logical_sync(coarse_step, speed)
            current_offset += coarse_step
            time.sleep(max(0.0, settle))
            score_plus, iqr_plus, n_plus = self._sample_focus_at_current_z(sample)
            sampled_points.append((current_offset, score_plus, iqr_plus))
            with self.af_points_lock:
                self.af_points.append((current_offset, score_plus, iqr_plus))
            self._set_af_status_safe(f"Fast AF Z+ 探测: {score_plus:.1f}, IQR={iqr_plus:.1f}")
            if score_plus > best_score:
                best_score = score_plus
                best_offset = current_offset
                best_iqr = iqr_plus
            self._move_z_logical_sync(-current_offset, speed)
            current_offset = 0

            if self._autofocus_stop_event.is_set():
                return

            self._set_af_status_safe("Fast Stable AF：探测方向 Z-")
            self._move_z_logical_sync(-coarse_step, speed)
            current_offset -= coarse_step
            time.sleep(max(0.0, settle))
            score_minus, iqr_minus, n_minus = self._sample_focus_at_current_z(sample)
            sampled_points.append((current_offset, score_minus, iqr_minus))
            with self.af_points_lock:
                self.af_points.append((current_offset, score_minus, iqr_minus))
            self._set_af_status_safe(f"Fast AF Z- 探测: {score_minus:.1f}, IQR={iqr_minus:.1f}")
            if score_minus > best_score:
                best_score = score_minus
                best_offset = current_offset
                best_iqr = iqr_minus
            self._move_z_logical_sync(-current_offset, speed)
            current_offset = 0

            if self._autofocus_stop_event.is_set():
                return

            left_better = score_minus > score_plus
            improvement_plus = score_plus > baseline_score * (1.0 + significant_improve_ratio)
            improvement_minus = score_minus > baseline_score * (1.0 + significant_improve_ratio)
            stable_baseline = baseline_iqr / max(baseline_score, 1.0) < 0.15
            if not improvement_plus and not improvement_minus:
                if stable_baseline:
                    self._set_af_status_safe("Fast AF：baseline 已足够稳定，当前位置可接受。")
                    return
                self._set_af_status_safe("Fast AF uncertain, fallback to Full Scan")
                self._move_z_logical_sync(-current_offset, speed)
                self._autofocus_full_scan_worker(scan_range, scan_step, speed, settle, sample)
                return

            search_direction = -1 if left_better else 1
            self._set_af_status_safe(f"Fast Stable AF：沿 {'Z-' if search_direction < 0 else 'Z+'} 方向爬坡")

            bad_count = 0
            total_steps = 0
            while abs(current_offset) + coarse_step <= max_range and total_steps < max_total_steps:
                if self._autofocus_stop_event.is_set():
                    return
                target_offset = current_offset + search_direction * coarse_step
                self._set_af_status_safe(f"Fast AF 爬坡: Z offset={target_offset}")
                self._move_z_logical_sync(target_offset - current_offset, speed)
                current_offset = target_offset
                time.sleep(max(0.0, settle))
                score, iqr, n = self._sample_focus_at_current_z(sample)
                sampled_points.append((current_offset, score, iqr))
                with self.af_points_lock:
                    self.af_points.append((current_offset, score, iqr))
                if score > best_score:
                    best_score = score
                    best_offset = current_offset
                    best_iqr = iqr
                    bad_count = 0
                elif score < best_score * (1.0 - significant_drop_ratio):
                    bad_count += 1
                else:
                    bad_count = 0
                self._set_af_status_safe(
                    f"Fast AF 爬坡: Z={current_offset}, index={score:.1f}, IQR={iqr:.1f}, best={best_score:.1f}"
                )
                if bad_count >= max_bad_direction_steps:
                    break
                total_steps += 1

            if len(sampled_points) < 3:
                self._set_af_status_safe("Fast AF 采样点不足，fallback to Full Scan")
                self._move_z_logical_sync(-current_offset, speed)
                self._autofocus_full_scan_worker(scan_range, scan_step, speed, settle, sample)
                return

            fine_range = max(coarse_step, 2 * fine_step)
            fine_offsets = [offset for offset in range(best_offset - fine_range, best_offset + fine_range + 1, fine_step)
                            if -max_range <= offset <= max_range]
            fine_offsets = sorted(set(fine_offsets))
            self._set_af_status_safe(f"Fast Stable AF：峰值附近精扫 {fine_offsets}")
            for target_offset in fine_offsets:
                if self._autofocus_stop_event.is_set():
                    return
                if target_offset == current_offset:
                    pass
                else:
                    self._move_z_logical_sync(target_offset - current_offset, speed)
                    current_offset = target_offset
                time.sleep(max(0.0, settle))
                score, iqr, n = self._sample_focus_at_current_z(sample)
                sampled_points.append((current_offset, score, iqr))
                with self.af_points_lock:
                    self.af_points.append((current_offset, score, iqr))
                if score > best_score or (score >= best_score * near_peak_ratio and iqr < best_iqr):
                    best_score = score
                    best_offset = current_offset
                    best_iqr = iqr
                self._set_af_status_safe(
                    f"Fast AF 精扫: Z={current_offset}, index={score:.1f}, IQR={iqr:.1f}, best={best_score:.1f}"
                )

            if not sampled_points:
                self._set_af_status_safe("Fast AF 没有有效采样点，fallback to Full Scan")
                self._move_z_logical_sync(-current_offset, speed)
                self._autofocus_full_scan_worker(scan_range, scan_step, speed, settle, sample)
                return

            peak_score = max(pt[1] for pt in sampled_points)
            candidates = [pt for pt in sampled_points if pt[1] >= peak_score * near_peak_ratio]
            if not candidates:
                self._set_af_status_safe("Fast AF 没有 near-best 区域，fallback to Full Scan")
                self._move_z_logical_sync(-current_offset, speed)
                self._autofocus_full_scan_worker(scan_range, scan_step, speed, settle, sample)
                return

            candidates.sort(key=lambda item: (item[2] / max(item[1], 1.0), abs(item[0] - 0)))
            final_offset = candidates[0][0]
            self._set_af_status_safe(f"Fast AF 选择 final_offset={final_offset}")
            if current_offset != final_offset:
                self._move_z_logical_sync(final_offset - current_offset, speed)
                current_offset = final_offset
            time.sleep(max(0.0, settle))
            confirm_score, confirm_iqr, n_confirm = self._sample_focus_at_current_z(sample)
            with self.af_points_lock:
                self.af_points.append((current_offset, confirm_score, confirm_iqr))
            if confirm_score >= peak_score * 0.90:
                self._set_af_status_safe(
                    f"Fast AF 完成：final Z={final_offset}, index={confirm_score:.1f}, peak={peak_score:.1f}"
                )
                self._set_status_safe("Fast Stable AF 完成。若结果不理想，可重试或使用 Full Scan。")
            else:
                self._set_af_status_safe(
                    f"Fast AF 可能不稳定：confirm={confirm_score:.1f}, peak={peak_score:.1f}. 可重试或使用 Full Scan。"
                )
                self._set_status_safe("Fast AF 已完成，但确认分数偏低。请考虑使用 Full Scan。")

        except Exception as exc:
            self.stage.stop_all()
            self._set_af_status_safe(f"Fast Stable AF 失败：{exc}")
            self._set_status_safe(f"Fast Stable AF 失败：{exc}。已尝试停止全部轴。")
        finally:
            self._autofocus_running = False

    def _autofocus_full_scan_worker(self, scan_range: int, scan_step: int, speed: int, settle: float, sample: float):
        current_offset = 0
        best_offset = 0
        best_score = -1.0

        try:
            # 重新选择 ROI，避免之前手动移动后 ROI 不适合。
            try:
                first_frame = self.camera.capture_frame()
                self.rois = auto_select_rois(first_frame, roi_count=AUTO_ROI_COUNT)
            except Exception:
                pass

            # 先采当前位置，作为 baseline。
            self._set_af_status_safe("自动对焦：采样当前位置 baseline")
            time.sleep(max(0.0, settle))
            score, iqr, n = self._sample_focus_at_current_z(sample)
            with self.af_points_lock:
                self.af_points.append((0, score, iqr))
            best_score = score
            best_offset = 0
            self._set_af_status_safe(f"AF baseline: Z=0, index={score:.1f}, frames={n}")

            if self._autofocus_stop_event.is_set():
                return

            # 移动到扫描起点：-scan_range。
            self._set_af_status_safe(f"自动对焦：移动到扫描起点 Z={-scan_range}")
            self._move_z_logical_sync(-scan_range, speed)
            current_offset = -scan_range

            offsets = list(range(-scan_range, scan_range + 1, scan_step))
            if offsets[-1] != scan_range:
                offsets.append(scan_range)

            for target_offset in offsets:
                if self._autofocus_stop_event.is_set():
                    return

                delta = target_offset - current_offset
                if delta != 0:
                    self._set_af_status_safe(f"自动对焦：移动 Z 到 offset={target_offset}")
                    self._move_z_logical_sync(delta, speed)
                    current_offset = target_offset

                time.sleep(max(0.0, settle))
                score, iqr, n = self._sample_focus_at_current_z(sample)

                with self.af_points_lock:
                    self.af_points.append((target_offset, score, iqr))

                if score > best_score:
                    best_score = score
                    best_offset = target_offset

                self._set_af_status_safe(
                    f"AF sampling: Z={target_offset}, index={score:.1f}, IQR={iqr:.1f}, best Z={best_offset}, best={best_score:.1f}"
                )

            if self._autofocus_stop_event.is_set():
                return

            # 回到最佳位置。
            delta_back = best_offset - current_offset
            self._set_af_status_safe(f"自动对焦：回到最佳 Z={best_offset}, index={best_score:.1f}")
            self._move_z_logical_sync(delta_back, speed)
            current_offset = best_offset

            # 最佳位置再确认一次，防止移动后抖动导致峰值不稳定。
            time.sleep(max(0.0, settle))
            confirm_score, confirm_iqr, n = self._sample_focus_at_current_z(sample)
            with self.af_points_lock:
                self.af_points.append((best_offset, confirm_score, confirm_iqr))

            self._set_af_status_safe(
                f"自动对焦完成：best Z={best_offset}, scan index={best_score:.1f}, confirm={confirm_score:.1f}, frames={n}"
            )
            self._set_status_safe("自动对焦完成。若结果不理想，可减小步距或增大采样时间后重试。")

        except Exception as exc:
            self.stage.stop_all()
            self._set_af_status_safe(f"自动对焦失败：{exc}")
            self._set_status_safe(f"自动对焦失败：{exc}。已尝试停止全部轴。")
        finally:
            self._autofocus_running = False

    def _set_status_safe(self, text: str):
        self.root.after(0, lambda: self.status_message.set(text))

    def _set_af_status_safe(self, text: str):
        self.root.after(0, lambda: self.af_status.set(text))

    # ---------------- shutdown ----------------

    def on_close(self):
        self._closing = True
        self._autofocus_stop_event.set()
        self._status_thread_stop.set()
        try:
            self.stage.stop_all()
        except Exception:
            pass
        try:
            self.stage.close()
        except Exception:
            pass
        try:
            self.camera.close()
        except Exception:
            pass
        self.root.destroy()


# ============================================================
# Main
# ============================================================

def main():
    root = tk.Tk()
    root.withdraw()

    dialog = StartupDialog(root)
    root.wait_window(dialog)

    if dialog.result is None:
        root.destroy()
        return

    port = dialog.result["port"]
    simulate = dialog.result["simulate_stage"]
    camera_index = dialog.result["camera_index"]

    # Open hardware before showing main GUI.
    try:
        stage = StageController(port=port, simulate=simulate)
        stage.open()
        if not stage.test_connection():
            proceed = messagebox.askyesno(
                "通信测试失败",
                "电机控制器通信测试失败。\n\n"
                "请检查串口、接线、供电、RS232/RS485。\n\n"
                "是否仍然进入 GUI？\n"
                "注意：继续后请不要执行运动，除非你确认只是测试命令不匹配。",
            )
            if not proceed:
                stage.close()
                root.destroy()
                return

        camera = CameraManager(camera_index=camera_index)
        camera.open(camera_index)

    except Exception as exc:
        messagebox.showerror("启动失败", str(exc))
        root.destroy()
        return

    root.deiconify()
    app = ProbeStationApp(root, stage, camera)
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    root.mainloop()


if __name__ == "__main__":
    # 避免某些 OpenCV/Windows 环境下工作目录异常。
    try:
        os.chdir(os.path.dirname(os.path.abspath(__file__)))
    except Exception:
        pass
    main()