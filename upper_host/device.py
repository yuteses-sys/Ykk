"""读写 STM32 的寄存器，也提供独立的演示数据。"""

from math import sin
from time import monotonic, sleep

from pymodbus.client import ModbusSerialClient
from pymodbus.exceptions import ModbusException
from pymodbus.pdu import ExceptionResponse
from serial import SerialException


TELEMETRY_ADDRESS = 0x0100
TELEMETRY_WORDS = 16
RUN_ADDRESS = 0x0200
RESET_ADDRESS = 0x0201
TARGET_ADDRESS = 0x0202
DEVICE_ID = 1
RTU_GAP_SECONDS = 0.002

STATES = {0: "idle", 1: "running", 2: "fault"}
ERRORS = {
    1: "固件不支持此功能",
    2: "固件不支持该寄存器，请核对固件版本",
    3: "寄存器数值超出允许范围",
    4: "开发板处理命令失败",
    6: "开发板当前状态不允许此操作，请查看电机状态和故障码",
}


class DeviceError(Exception):
    """串口或应答异常。写入超时后，命令是否执行需要回读。"""


class DeviceRejected(Exception):
    """开发板明确返回拒绝。"""


def signed(word):
    return word - 65536 if word & 0x8000 else word


def decode_telemetry(words):
    if len(words) != TELEMETRY_WORDS or words[0] != 1:
        raise DeviceError("遥测寄存器格式不匹配，请核对 STM32 固件")

    _, valid, state, fault, speed, target, duty, mv, ma, motor, driver, x, y, z, rms, peak = words
    motor_valid = bool(valid & 1)
    voltage = mv / 1000 if valid & 2 else None
    current = signed(ma) / 1000 if valid & 4 else None
    return {
        "state": STATES.get(state) if motor_valid else None,
        "fault": fault if motor_valid else None,
        "overload_warning": bool(valid & 0x80) if motor_valid else None,
        "speed_cps": signed(speed) if motor_valid else None,
        "target_cps": target if motor_valid else None,
        "duty_pct": signed(duty) / 10 if motor_valid else None,
        "voltage_v": voltage,
        "current_a": current,
        "power_w": round(voltage * current, 3) if voltage is not None and current is not None else None,
        "motor_temp_c": signed(motor) / 100 if valid & 8 else None,
        "driver_temp_c": signed(driver) / 100 if valid & 16 else None,
        "accel_x": signed(x) if valid & 32 else None,
        "accel_y": signed(y) if valid & 32 else None,
        "accel_z": signed(z) if valid & 32 else None,
        "vibration_rms_g": rms / 1000 if valid & 0x40 else None,
        "vibration_peak_g": peak / 1000 if valid & 0x40 else None,
    }


class SerialDevice:
    def __init__(self, port):
        self.port = port
        self.next_request_at = 0.0
        self.client = ModbusSerialClient(
            port, baudrate=115200, bytesize=8, parity="N", stopbits=1,
            timeout=0.35, retries=0,
        )

    def _request(self, method, address, **args):
        try:
            if not self.client.connect():
                raise DeviceError(f"无法打开串口 {self.port}")
            wait = self.next_request_at - monotonic()
            if wait > 0:
                sleep(wait)
            response = method(address, device_id=DEVICE_ID, **args)
        except (OSError, SerialException, ModbusException) as error:
            raise DeviceError(f"串口 {self.port} 未收到有效应答") from error
        finally:
            self.next_request_at = monotonic() + RTU_GAP_SECONDS
        if isinstance(response, ExceptionResponse):
            code = response.exception_code
            raise DeviceRejected(ERRORS.get(code, f"开发板返回异常码 {code}"))
        if response is None or response.isError():
            raise DeviceError("Modbus 应答无效")
        return response

    def read(self):
        response = self._request(self.client.read_holding_registers, TELEMETRY_ADDRESS, count=TELEMETRY_WORDS)
        return decode_telemetry(response.registers)

    def write(self, action, target):
        if action == "reset":
            address, value = RESET_ADDRESS, 1
        elif action == "set_target":
            address, value = TARGET_ADDRESS, target
        else:
            address, value = RUN_ADDRESS, target if action == "run" else 0
        response = self._request(self.client.write_register, address, value=value)
        if response.address != address or response.registers != [value]:
            raise DeviceError("写入回显与请求不一致")

    def close(self):
        self.client.close()


class DemoDevice:
    def __init__(self):
        self.started = monotonic()
        self.last_read = self.started
        self.state = "running"
        self.speed = 880.0
        self.target = 900

    def read(self):
        now = monotonic()
        seconds = now - self.started
        desired = self.target + 12 * sin(seconds / 2.7) if self.target else 0
        self.speed += (desired - self.speed) * min(1.0, (now - self.last_read) * 2)
        self.last_read = now
        voltage = round(12 + 0.14 * sin(seconds / 5), 3)
        current = round(0.031 + self.speed / 18000 + 0.008 * sin(seconds / 2), 3)
        return {
            "state": self.state, "fault": 0, "overload_warning": False,
            "speed_cps": round(self.speed),
            "target_cps": self.target, "duty_pct": round(self.target / 100, 1),
            "voltage_v": voltage, "current_a": current, "power_w": round(voltage * current, 3),
            "motor_temp_c": round(29.6 + 1.3 * sin(seconds / 17), 2),
            "driver_temp_c": round(31.2 + 0.8 * sin(seconds / 19), 2),
            "accel_x": round(110 + 18 * sin(seconds * 2)),
            "accel_y": round(-34 + 15 * sin(seconds * 3)),
            "accel_z": round(16380 + 23 * sin(seconds * 4)),
            "vibration_rms_g": round(0.025 + 0.008 * sin(seconds * 2), 3),
            "vibration_peak_g": round(0.050 + 0.014 * sin(seconds * 2), 3),
        }

    def write(self, action, target):
        if action == "set_target" and self.state != "running":
            raise DeviceRejected("电机已停止，请重新确认启动")
        if action in ("run", "set_target"):
            self.state, self.target = "running", target
        elif action == "stop":
            self.state, self.target = "idle", 0

    def close(self):
        pass
