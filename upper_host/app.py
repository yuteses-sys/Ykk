"""启动采集线程和网页服务。"""

import argparse
from concurrent.futures import Future, TimeoutError
from contextlib import closing
from datetime import datetime, timezone
from hmac import compare_digest
from ipaddress import ip_address
import json
import logging
from os import environ
from pathlib import Path
from queue import Empty, Full, Queue
import sqlite3
from threading import Event, Lock, Thread
from time import monotonic, sleep, time

from flask import Flask, Response, jsonify, render_template, request
from waitress import serve

from device import DemoDevice, DeviceError, DeviceRejected, SerialDevice


ROOT = Path(__file__).resolve().parent
LOG = logging.getLogger(__name__)
MIN_TARGET = 600
MAX_TARGET = 1200
TARGET_ACTIONS = ("run", "set_target")


def utc_timestamp(milliseconds):
    return datetime.fromtimestamp(milliseconds / 1000, timezone.utc).isoformat(timespec="milliseconds")


class History:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with closing(self.connect()) as database, database:
            database.execute("PRAGMA journal_mode=WAL")
            database.execute("""CREATE TABLE IF NOT EXISTS samples (
                id INTEGER PRIMARY KEY, sampled_ms INTEGER NOT NULL, values_json TEXT NOT NULL
            )""")
            database.execute("CREATE INDEX IF NOT EXISTS samples_time ON samples(sampled_ms)")

    def connect(self):
        return sqlite3.connect(self.path, timeout=2)

    def add(self, sampled_ms, values):
        with closing(self.connect()) as database, database:
            database.execute("INSERT INTO samples(sampled_ms, values_json) VALUES (?, ?)",
                             (sampled_ms, json.dumps(values, allow_nan=False)))

    def read(self, minutes):
        window_ms = minutes * 60_000
        cutoff = int(time() * 1000) - window_ms
        with closing(self.connect()) as database:
            if minutes <= 15:
                rows = database.execute("""SELECT sampled_ms, values_json FROM samples
                    WHERE sampled_ms >= ? ORDER BY sampled_ms, id""", (cutoff,))
            else:
                bucket_ms = window_ms // 1200
                rows = database.execute("""SELECT sampled_ms, values_json FROM samples
                    WHERE id IN (SELECT MAX(id) FROM samples WHERE sampled_ms >= ?
                        GROUP BY sampled_ms / ?) ORDER BY sampled_ms, id""", (cutoff, bucket_ms))
            return [{**json.loads(values), "timestamp": utc_timestamp(sampled_ms)}
                    for sampled_ms, values in rows]


class Monitor:
    def __init__(self, device, history, mode, control_enabled=False, period=1.0):
        self.device = device
        self.history = history
        self.mode = mode
        self.control_enabled = control_enabled
        self.period = period
        self.snapshot = {"mode": mode, "online": False, "control_enabled": control_enabled,
                         "timestamp": None, "error": "正在等待首次采样", "sample": None}
        self.snapshot_lock = Lock()
        self.command_lock = Lock()
        self.commands = Queue(maxsize=1)
        self.stopping = Event()
        self.thread = Thread(target=self._loop, name="monitor", daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stopping.set()
        if self.thread.is_alive():
            self.thread.join(timeout=5)

    def live(self):
        with self.snapshot_lock:
            return self.snapshot.copy()

    def _poll(self, record=False):
        try:
            values = self.device.read()
        except (DeviceError, DeviceRejected) as error:
            self.device.close()
            with self.snapshot_lock:
                previous = self.snapshot["error"]
                self.snapshot.update(online=False, error=str(error))
            if previous != str(error):
                LOG.warning("采集失败 | %s", error)
            return None

        now = int(time() * 1000)
        error = None
        if record and any(value is not None for value in values.values()):
            try:
                self.history.add(now, values)
            except sqlite3.Error:
                LOG.exception("历史数据保存失败")
                error = "实时通信正常，历史数据保存失败"
        with self.snapshot_lock:
            reconnected = not self.snapshot["online"]
            self.snapshot.update(online=True, timestamp=utc_timestamp(now), sample=values, error=error)
        if reconnected:
            LOG.info("%s采集已连接", "串口" if self.mode == "serial" else "演示")
        return values

    def _loop(self):
        next_poll = monotonic()
        try:
            while not self.stopping.is_set():
                if monotonic() >= next_poll:
                    self._poll(record=True)
                    next_poll = monotonic() + self.period
                try:
                    action, target, result = self.commands.get(timeout=max(0, next_poll - monotonic()))
                except Empty:
                    continue
                if not result.set_running_or_notify_cancel():
                    continue
                if self.stopping.is_set():
                    result.set_result((503, "采集服务正在关闭"))
                    continue
                try:
                    result.set_result(self._apply(action, target))
                except Exception:
                    LOG.exception("处理电机命令失败")
                    result.set_result((503, "命令处理失败，请查看电机状态"))
        finally:
            self.device.close()

    def command(self, action, target):
        if not self.control_enabled:
            return 403, "当前为只读监控模式"
        if not self.live()["online"]:
            return 503, "设备离线，未发送命令"
        if not self.command_lock.acquire(blocking=False):
            return 409, "上一条命令正在确认"
        try:
            result = Future()
            try:
                self.commands.put_nowait((action, target, result))
            except Full:
                return 409, "有一条待处理命令，请稍后再试"
            try:
                return result.result(timeout=4)
            except TimeoutError:
                if result.cancel():
                    return 503, "等待采集线程超时，未发送命令"
                return 503, "等待命令结果超时，请查看电机状态"
        finally:
            self.command_lock.release()

    def _apply(self, action, target):
        # 写前读一次，避免用上一秒的页面状态决定能否启动。
        before = self._poll()
        if before is None:
            return 503, "设备离线，未发送命令"
        state = before["state"]
        if action == "run" and state not in {"idle", "running"}:
            return 409, "当前电机状态不允许启动或调整目标"
        if action == "set_target" and state != "running":
            return 409, "电机已停止，请重新确认启动"
        if action == "reset" and state != "fault":
            return 409, "只有普通故障锁存时才能请求复位"

        try:
            self.device.write(action, target)
        except DeviceRejected as error:
            self._poll()
            return 409, str(error)
        except DeviceError:
            # 写入超时也有可能已执行。继续读状态，禁止重发控制指令。
            self.device.close()

        deadline = monotonic() + 1.2
        while monotonic() < deadline and not self.stopping.is_set():
            sleep(0.05)
            latest = self._poll()
            if latest is None:
                continue
            if action in TARGET_ACTIONS:
                if latest["state"] == "running" and latest["target_cps"] == target:
                    return 200, f"目标已确认为 {target} 计数/秒"
                if latest["state"] == "fault":
                    return 409, "开发板进入故障状态，请查看故障码"
            if action == "stop" and latest["state"] in {"idle", "fault"} and latest["duty_pct"] == 0:
                return 200, "已确认驱动输出关闭，转轴可能仍在减速"
            if action == "reset" and latest["state"] == "idle" and latest["fault"] == 0:
                return 200, "普通故障已复位，电机处于待机状态"
        return 409, "未回读到目标状态，请检查设备和故障码"


def create_app(monitor, password=None, local_only=False):
    app = Flask(__name__)
    if local_only:
        app.config["TRUSTED_HOSTS"] = ["localhost", "127.0.0.1", "[::1]"]

    @app.before_request
    def require_password():
        if password:
            auth = request.authorization
            if not (auth and auth.type == "basic" and auth.username == "ykk" and
                    compare_digest((auth.password or "").encode(), password.encode())):
                return Response("请输入监控账户和密码", 401,
                                {"WWW-Authenticate": 'Basic realm="YKK monitor", charset="UTF-8"'})

    @app.after_request
    def prevent_stale_cache(response):
        if request.path.startswith("/api/"):
            response.headers["Cache-Control"] = "no-store"
        return response

    @app.get("/")
    def index():
        return render_template("index.html")

    @app.get("/api/live")
    def live():
        return jsonify(monitor.live())

    @app.get("/api/history")
    def history():
        minutes = request.args.get("minutes", default="15")
        if not minutes.isascii() or not minutes.isdecimal() or len(minutes) > 4 or not 1 <= int(minutes) <= 1440:
            return jsonify(error="查询区间应为 1 到 1440 分钟"), 400
        try:
            return jsonify(samples=monitor.history.read(int(minutes)))
        except sqlite3.Error:
            LOG.exception("读取历史数据库失败")
            return jsonify(error="历史数据库暂时无法读取"), 503

    @app.post("/api/control")
    def control():
        payload = request.get_json(silent=True)
        if not isinstance(payload, dict) or payload.get("action") not in (*TARGET_ACTIONS, "stop", "reset"):
            return jsonify(ok=False, message="控制指令无效"), 400
        action = payload["action"]
        target = payload.get("target_cps")
        if action in TARGET_ACTIONS and (type(target) is not int or not MIN_TARGET <= target <= MAX_TARGET):
            return jsonify(ok=False, message="目标速度须为 600 到 1200 之间的整数"), 400
        status, message = monitor.command(action, target)
        return jsonify(ok=status == 200, message=message), status

    return app


def main():
    parser = argparse.ArgumentParser(description="STM32 电机监控上位机")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="使用演示数据")
    mode.add_argument("--serial", metavar="PORT", help="连接指定串口，例如 COM10")
    parser.add_argument("--host", default="127.0.0.1", help="网页监听地址")
    parser.add_argument("--port", type=int, default=8080, help="网页端口")
    parser.add_argument("--db", type=Path, help="数据库路径")
    parser.add_argument("--enable-control", action="store_true", help="启用实际串口控制")
    args = parser.parse_args()
    if args.enable_control and not args.serial:
        parser.error("--enable-control 需要与 --serial 一起使用，演示模式已支持模拟按钮")

    local_only = args.host in ("localhost", "127.0.0.1", "::1")
    password = environ.get("YKK_CONTROL_PASSWORD")
    if args.enable_control and not local_only and not password:
        parser.error("开启局域网控制前，请设置 YKK_CONTROL_PASSWORD")
    if not 1 <= args.port <= 65535:
        parser.error("网页端口范围为 1 到 65535")

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    logging.getLogger("pymodbus").setLevel(logging.CRITICAL)
    mode_name = "serial" if args.serial else "demo"
    path = args.db or ROOT / "data" / ("monitor.sqlite3" if args.serial else "demo.sqlite3")
    device = SerialDevice(args.serial) if args.serial else DemoDevice()
    monitor = Monitor(device, History(path), mode_name, args.enable_control or not args.serial)
    app = create_app(monitor, password, local_only)
    try:
        address = ip_address(args.host)
        url_host = f"[{address}]" if address.version == 6 else args.host
    except ValueError:
        url_host = args.host
    LOG.info("%s | http://%s:%s | %s", f"串口 {args.serial}" if args.serial else "演示模式",
             url_host, args.port, path)
    monitor.start()
    try:
        serve(app, host=args.host, port=args.port, threads=4, max_request_body_size=16384)
    finally:
        monitor.stop()


if __name__ == "__main__":
    main()
