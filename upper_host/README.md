# STM32 直流电机监控上位机

一个 Python 程序负责串口和数据库。浏览器打开一个页面，就能看实时状态、历史曲线，并在开启控制时提交启停、目标转速和普通故障复位请求。

## 在 Windows 上打开

在本工程里双击 `start_demo.cmd`，在浏览器打开 <http://127.0.0.1:8080>。页面右上角会标明演示模式，按钮使用模拟电机。第一次启动且没有虚拟环境时，脚本会安装依赖。

也可以在 `upper_host` 下手动启动，使用 Python 3.10 或更新版本。

```powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe app.py --demo
```

### 连接 STM32

STM32 需要烧录本次构建的 `MDK-ARM/Ykk/Ykk.hex`。以前的固件只提供 `0x1234` 测试寄存器。接上 USB 转 RS485，用设备管理器确认串口号，然后运行只读版本。这里以此前用过的 `COM10` 为例。

```powershell
.\.venv\Scripts\python.exe app.py --serial COM10
```

先确认页面的电压、电流和电机状态正常。台架有人值守且确认可试转时，再关闭只读程序，增加 `--enable-control` 启动。

```powershell
.\.venv\Scripts\python.exe app.py --serial COM10 --enable-control
```

运行速度的单位是编码器计数/秒，当前台架范围为 600 至 1200。停止后页面会根据串口回读确认驱动输出关闭。转轴可能因惯性继续转动。网页的复位按钮只提交普通软件故障复位，物理急停由现场操作。停止演示或上位机用 `Ctrl+C`。实板运行时，退出上位机或拔线会中断监控，电机继续由 STM32 管理。

`--port` 可指定网页端口，`--db` 可指定数据库位置。默认演示库为 `data/demo.sqlite3`，实板库为 `data/monitor.sqlite3`。

## 技术栈

| 技术 | 在本项目里做什么 |
|---|---|
| Python | 后台每秒采集一批寄存器，处理网页提交的控制命令 |
| PyModbus + pySerial | 通过串口收发 Modbus RTU（串行通信协议）帧，处理功能码、应答和 CRC（循环冗余校验） |
| Flask + Waitress | Flask 写网页和数据接口，Waitress 启动网页服务 |
| SQLite | 用一个数据库文件保存带时间戳的采样 |
| HTML、CSS、JavaScript | 页面内容、样式和按钮交互。Canvas（浏览器画布）绘制趋势图 |
| systemd | 在树莓派上管理上位机服务，支持开机启动和失败后重启 |

## 按数据流读代码

### 1. STM32 怎么上传数据

`Software_app/rs485_task.c` 的 `ReadTelemetry()` 从电机任务和传感器任务取最新状态，再压成一块 16 位寄存器。例如电压 `12.340 V` 编成 `12340`，电流 `-0.025 A` 编成有符号的 `-25`。有效位标记传感器采样是否还可用。

`Software_app/modbus_rtu.c` 解析 `0x03` 读寄存器和 `0x06` 写单个寄存器。两种请求的寄存器地址和参数都在相同的位置，因此共用解析逻辑。末尾沿用原来的 `Modbus_Crc16()`。

### 2. Python 怎么从寄存器拿到电流

`device.py` 的 `SerialDevice.read()` 一次读 16 个寄存器，交给 `decode_telemetry()`。以电流为例，先检查有效位，再恢复有符号值和单位。

```python
current = signed(ma) / 1000 if valid & 4 else None
```

`None` 表示当前没有有效数据，网页会显示 `—`。功率使用同一批返回的电压乘电流估算。网页可同时查看三轴原始计数，以及振动均方根和峰值。旧固件在振动有效位清零时仍可正常读取其他寄存器。

### 3. 网页怎么显示实时和历史数据

`app.py` 的 `Monitor._loop()` 每秒采集一次。最新一批数据在内存里供 `/api/live` 读取，有效采样也写入 SQLite。`/api/history` 根据时间范围查数据库。

`static/dashboard.js` 定时读取接口，更新 `templates/index.html` 的数字和趋势图。串口失败时，界面显示离线，旧读数标为上次采样，数据库也停止写入旧值。串口恢复后自动继续采集。

### 4. 从网页点一次停止会发生什么

1. 浏览器把 `{ "action": "stop" }` 发给 `/api/control`。
2. `Monitor.command()` 将命令交给采集线程。同一个线程负责串口读写，以免两个请求交错。
3. Python 使用 `0x06` 向 `0x0200` 写入 `0`。STM32 的 RS485 任务将停止请求交给电机任务。
4. `Monitor._apply()` 再使用 `0x03` 回读状态和占空比。回读到待机或故障停机且占空比为零时，页面才显示驱动输出已关闭。写入应答丢失时仍检查状态，控制写入不会自动重发。

网页上的「应用目标」使用单独的 `0x0202`。即使点击时的页面还显示运行，只要电机任务收到命令时已经停机，就不会因此重新启动。

## 寄存器对照

串口参数为 115200、8 数据位、无校验、1 停止位，设备地址为 `1`。`0x03` 可从 `0x0100` 一次读取下表 16 个字，也可读取连续子区间。表中地址为请求帧里的实际地址。

| 地址 | 内容 | 单位或说明 |
|---|---|---|
| `0x0100` | 格式版本 | 当前为 `1` |
| `0x0101` | 有效位与预警 | 位 0 至 6 依次为电机、电压、电流、电机温度、驱动温度、加速度、振动指标有效。位 7 为过载预警 |
| `0x0102`、`0x0103` | 电机状态、故障码 | 状态 `0` 待机、`1` 运行、`2` 故障。故障码见 `motor_speed_task.h` |
| `0x0104`、`0x0105` | 实际、目标速度 | 计数/秒，实际速度可带符号 |
| `0x0106` | 占空比 | 有符号千分比 |
| `0x0107`、`0x0108` | 电压、电流 | 毫伏、带符号毫安 |
| `0x0109`、`0x010A` | 电机、驱动温度 | 带符号的百分之一摄氏度 |
| `0x010B` 至 `0x010D` | 加速度 X、Y、Z | 带符号的原始计数 |
| `0x010E`、`0x010F` | 振动均方根、峰值 | 千分之一标准重力加速度（mg），位 6 有效时使用 |
| `0x0200` | 写运行命令 | `0` 停止，`600` 至 `1200` 启动或更改目标 |
| `0x0201` | 写普通故障复位 | 写入 `1` 请求复位 |
| `0x0202` | 写运行中的新目标 | `600` 至 `1200`，电机须已在运行 |

读地址 `0x0000`、数量 `1` 仍会返回 `0x1234`。写命令的正常回显表示请求进入电机任务处理流程，最终状态通过读寄存器确认。`0x02` 表示地址非法，`0x03` 表示值非法，`0x06` 表示本次请求未能入队。

## 部署到树莓派

把本目录的源码和 `deploy` 复制到树莓派的 `/opt/ykk-upper-host`，在树莓派上创建新的虚拟环境并安装依赖。

如果系统缺少 `venv` 模块，先执行 `sudo apt install python3-venv`。

```bash
cd /opt/ykk-upper-host
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

接好 USB 转 RS485 后查看 `/dev/serial/by-id/` 或 `/dev/ttyUSB*`，确认设备路径。用实际路径替换下面的示例。

```bash
.venv/bin/python app.py --serial /dev/ttyUSB0 --host 0.0.0.0
```

启动后在同一局域网访问 `http://树莓派IP:8080`。如需开机自动启动，创建服务账户并安装服务文件。

```bash
sudo useradd --system --no-create-home --shell /usr/sbin/nologin ykk-monitor
sudo install -m 0644 deploy/ykk-monitor.service /etc/systemd/system/ykk-monitor.service
sudo systemctl daemon-reload
sudo systemctl enable --now ykk-monitor
sudo journalctl -u ykk-monitor -f
```

服务默认使用 `/dev/ttyUSB0`。设备路径不同时，在 `/etc/default/ykk-monitor` 写入 `RS485_PORT=/dev/serial/by-id/实际设备名` 后重启服务。系统服务默认只读。需要从可信局域网控制时，给该环境文件设置仅管理员可读的权限和 `YKK_CONTROL_PASSWORD`，并通过 `systemctl edit ykk-monitor` 覆盖 `ExecStart`，增加 `--enable-control`。登录名为 `ykk`。此部署使用普通 HTTP，控制口令用于可信台架网络内的访问。

## 这次的验证范围

Windows 演示、网页操作、历史查询、RTU 帧模拟，以及 Keil 固件构建均已验证。Linux 启动和服务配置已在 WSL（Windows 的 Linux 子系统）中检查。实板需要接好 USB 转 RS485 和 J-Link 后烧录联调。树莓派实际部署、全系统长时间运行和脱机保护测试需在对应台架上执行。振动均方根值和保护阈值写入等接口仍需下位机支持。
