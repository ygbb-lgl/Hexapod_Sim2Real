import serial
import threading
import time
import struct
import math
from typing import Optional


"""Cable tension estimation from a 6-axis force/torque sensor with a guide pulley.

This script parses M8218 frames and estimates cable tension.

Default behavior preserves the previous implementation (use -Fz only).
If the rope does not press along the sensor Z axis, enabling the force-norm
based method is usually more robust, *provided the rope turn angle is known
and approximately constant*.
"""

# Historical calibration constants (kept for reference; not used by default).
PULL_FORCE_OFFSET = 2.1008
PULL_FORCE_SCALE = 0.6057

# --- Tension estimation configuration ---
# method: "axis" -> use one force axis (legacy)
#         "norm" -> use ||[Fx,Fy,Fz]|| and pulley turn-angle model
TENSION_METHOD = "norm"  # "axis" or "norm" norm更好

# For method == "axis"
AXIS_NAME = "z"          # "x" | "y" | "z"
AXIS_SIGN = -1.0         # multiply selected axis by this sign before model

# For method == "norm"
# Rope turn angle between the two segments at the pulley (degrees).
# If your rope is deflected by 120 deg, set 120.0 (then 2*cos(60)=1).
ROPE_TURN_ANGLE_DEG = 6.09

# Optional constant force bias subtraction (in sensor frame), if needed.
# Keep as zeros if you already handle zeroing elsewhere.
FORCE_BIAS_XYZ = (0.0, 0.0, 0.0)

# First-order low-pass filter applied after tension estimation.
# filtered = alpha * current + (1 - alpha) * previous_filtered
TENSION_LPF_ALPHA = 0.8


CABLE_TENSION_SERIAL_PORT = "/dev/ttyUSB0"  # 按实际设备修改，例如 /dev/ttyACM0


def estimate_tension_from_xyz(fx: float, fy: float, fz: float) -> float:
    """根据三轴力返回标定后的绳索拉力，单位 N。"""
    tension = -14.1971839 - 0.926052852 * fx + 0.868776996 * fy - 0.394847898 * fz
    return round(max(0.0, tension), 2)


class SensorDataParser:
    """
    解析来自传感器的 M8218 数据帧 (0xAA 0x55 开头)
    """
    def __init__(self):
        self.buffer = bytearray()
        self._lock = threading.Lock()
        self.last_cable_tension: Optional[float] = None
        self.last_cable_tension_raw: Optional[float] = None
        self.last_force_xyz: Optional[tuple[float, float, float]] = None
        self.last_update_time: Optional[float] = None
        self._filtered_cable_tension: Optional[float] = None

    def get_cable_tension(self) -> Optional[float]:
        """返回最近一次解析得到的滤波张力（未解析到有效帧时为 None）。"""
        with self._lock:
            return self.last_cable_tension

    def get_cable_tension_raw(self) -> Optional[float]:
        """返回最近一次解析得到的未滤波张力（未解析到有效帧时为 None）。"""
        with self._lock:
            return self.last_cable_tension_raw

    def get_force_xyz(self) -> Optional[tuple[float, float, float]]:
        """返回最近一次解析到的三轴力 (Fx,Fy,Fz)。"""
        with self._lock:
            return self.last_force_xyz

    def _filter_tension(self, cable_tension: float) -> float:
        if self._filtered_cable_tension is None:
            self._filtered_cable_tension = float(cable_tension)
        else:
            alpha = float(TENSION_LPF_ALPHA)
            self._filtered_cable_tension = (
                alpha * float(cable_tension)
                + (1.0 - alpha) * self._filtered_cable_tension
            )
        return float(self._filtered_cable_tension)

    @staticmethod
    def _estimate_tension_from_force(fx: float, fy: float, fz: float) -> float:
        """Estimate tension from force components in sensor frame."""
        bx, by, bz = FORCE_BIAS_XYZ
        fx -= bx
        fy -= by
        fz -= bz

        if TENSION_METHOD == "axis":
            axis_value = {"x": fx, "y": fy, "z": fz}.get(AXIS_NAME)
            if axis_value is None:
                raise ValueError(f"Invalid AXIS_NAME: {AXIS_NAME}")
            # Legacy assumption: tension equals projected force scaled by geometry.
            # If your old formula was tension = -fz/(2*cos(60deg)), that is
            # equivalent to ROPE_TURN_ANGLE_DEG=120 and using only Z projection.
            effective_force = AXIS_SIGN * axis_value
            denom = 2.0 * math.cos(math.radians(ROPE_TURN_ANGLE_DEG / 2.0))
            return effective_force / denom

        if TENSION_METHOD == "norm":
            force_norm = math.sqrt(fx * fx + fy * fy + fz * fz)
            denom = 2.0 * math.cos(math.radians(ROPE_TURN_ANGLE_DEG / 2.0))
            if abs(denom) < 1e-6:
                raise ZeroDivisionError("Invalid rope turn angle (denominator ~ 0)")
            return force_norm / denom

        raise ValueError(f"Invalid TENSION_METHOD: {TENSION_METHOD}")

    def parse(self, data):
        self.buffer.extend(data)
        
        while True:
            # 查找帧头 0xAA 0x55
            head_index = self.buffer.find(b'\xAA\x55')
            if head_index == -1:
                # 没找到帧头，为了防止buffer无限增长，只保留最后1个字节
                if len(self.buffer) > 1:
                    self.buffer = self.buffer[-1:]
                break

            # 检查数据是否足够长 (帧头2 + 长度2 + 序列号2 + 数据24 + 校验1 = 31字节)
            if len(self.buffer) < head_index + 31:
                # 数据不完整，等待更多数据
                # 如果帧头不在buffer开头，说明前面是无效数据，可以丢弃
                if head_index > 0:
                    self.buffer = self.buffer[head_index:]
                break

            # 提取可能是一个完整帧的数据
            frame = self.buffer[head_index : head_index + 31]

            # 校验数据长度字段
            frame_len = int.from_bytes(frame[2:4], 'big')
            if frame_len != 27:
                # 长度不对，说明这不是一个有效帧的开始，丢弃帧头并继续搜索
                self.buffer = self.buffer[head_index + 2:]
                continue

            # 校验和
            checksum_from_sensor = frame[30]
            calculated_checksum = sum(frame[6:30]) & 0xFF # 校验和是从第6个字节开始到数据结束
            
            if checksum_from_sensor == calculated_checksum:
                # 校验成功，解析数据
                # 数据从第6个字节开始，每个浮点数4字节
                try:
                    fx, fy, fz, mx, my, mz = struct.unpack('<ffffff', frame[6:30])
                    cable_tension = self._estimate_tension_from_force(fx, fy, fz)
                    cable_tension_filtered = self._filter_tension(cable_tension)
                    with self._lock:
                        self.last_cable_tension_raw = float(cable_tension)
                        self.last_cable_tension = float(cable_tension_filtered)
                        self.last_force_xyz = (float(fx), float(fy), float(fz))
                        self.last_update_time = time.time()
                    # print(f"M8218 = {fx:10.6f}, {fy:10.6f}, {fz:10.6f},   {mx:10.6f}, {my:10.6f}, {mz:10.6f}")
                    # print(f'{fz:10.6f}')
                except struct.error as e:
                    print(f"数据解析错误: {e}")
                except Exception as e:
                    print(f"张力估算错误: {e}")

                # 处理完一帧，从缓冲区删除
                self.buffer = self.buffer[head_index + 31:]
            else:
                # 校验失败，丢弃帧头并继续搜索
                self.buffer = self.buffer[head_index + 1:]


class CableTensionSensor:
    """
    封装的传感器类，提供类似 IMUSDK 的对象实例化、启动线程和提取数据的接口
    """
    def __init__(self, port, baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.is_running = False
        self.read_thread = None
        self.parser = SensorDataParser()

    def start(self):
        try:
            self.ser = serial.Serial(
                self.port,
                self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_TWO,
                timeout=1
            )
            print(f"成功打开拉力传感器串口 {self.port}")
        except serial.SerialException as e:
            print(f"打开拉力传感器串口 {self.port} 失败: {e}")
            return False

        self.is_running = True
        # 调线程读取串口数据，解析器在内部处理数据并更新最新张力值
        self.read_thread = threading.Thread(target=self._read_loop, daemon=True)
        self.read_thread.start()
        
        # 配置传感器
        self._configure_sensor()
        
        return True

    def _send_command(self, command, params=""):
        at_command = f"AT+{command}={params}\r\n"
        print(f"发送指令: {at_command.strip()}")
        try:
            self.ser.write(at_command.encode('ascii'))
            # C++版本有复杂的ACK等待，这里简化为简单延时
            # 因为主要功能是接收GSD数据，ACK不是关键路径
            time.sleep(0.2) 
        except serial.SerialException as e:
            print(f"发送指令失败: {e}")

    def _configure_sensor(self):
        # # 执行传感器清零
        # self._send_command("ADJZF", "1;1;1;1;1;1;1;1")
        # time.sleep(10.0)  # 等待清零完成
        # print("传感器清零完成")
        # 设置采样率
        self._send_command("SMPF", "200")
        # 设置数据校验模式
        self._send_command("DCKMD", "SUM")
        # 开始持续上传数据
        self._send_command("GSD", "")
        print("传感器配置完成，开始接收数据...")

    def _read_loop(self):
        while self.is_running:
            try:
                if self.ser and self.ser.in_waiting > 0:
                    data = self.ser.read(self.ser.in_waiting)
                    # 将收到的数据送给解析器处理
                    self.parser.parse(data)
            except serial.SerialException as e:
                print(f"读取串口时发生错误: {e}")
                self.is_running = False
                break
            time.sleep(0.005) 

    def get_cable_tension(self) -> Optional[float]:
        return self.parser.get_cable_tension()
    
    def get_cable_tension_raw(self) -> Optional[float]:
        return self.parser.get_cable_tension_raw()

    def get_force_xyz(self) -> Optional[tuple[float, float, float]]:
        return self.parser.get_force_xyz()

    def get_calibrated_tension(self) -> Optional[float]:
        """直接返回由 Fx、Fy、Fz 标定得到的拉力，单位 N。"""
        force_xyz = self.parser.get_force_xyz()
        if force_xyz is None:
            return None
        return estimate_tension_from_xyz(*force_xyz)

    def stop(self):
        self.is_running = False
        if self.read_thread:
            self.read_thread.join()
        if self.ser and self.ser.is_open:
            self.ser.close()
            print("拉力传感器串口已关闭")


if __name__ == "__main__":    
    sensor = CableTensionSensor(port=CABLE_TENSION_SERIAL_PORT, baudrate=115200)
    
    if sensor.start():
        print("传感器测力线程已启动，按 Ctrl+C 停止。")
        try:
            while True:
                latest = sensor.get_cable_tension()
                if latest is not None:
                    raw = sensor.get_cable_tension_raw()
                    fxyz = sensor.get_force_xyz()
                    if fxyz is None:
                        print(f"cable_tension = {latest:.6f} | raw = {raw:.6f}")
                    else:
                        fx, fy, fz = fxyz
                        calibrated_tension = estimate_tension_from_xyz(fx, fy, fz)
                        print(
                            f"原方法拉力 = {latest:.6f} N | "
                            f"标定公式拉力 = {calibrated_tension:.6f} N | "
                            f"Fx,Fy,Fz = {fx:.3f},{fy:.3f},{fz:.3f}"
                        )
                time.sleep(0.1)  # 模拟主控制循环提取数据
        except KeyboardInterrupt:
            print("\n正在停止程序...")
            sensor.stop()
            print("程序已退出。")
