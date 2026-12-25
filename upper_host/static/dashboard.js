"use strict";

const byId = (id) => document.getElementById(id);
const controls = {
    target: byId("target-input"),
    run: byId("run-motor"),
    stop: byId("stop-motor"),
    reset: byId("reset-fault"),
};
const chart = byId("history-chart");
const context = chart.getContext("2d");
const chartMessage = byId("chart-message");
const chartTooltip = byId("chart-tooltip");
const historyWindow = byId("history-window");
const charts = {
    speed: { unit: "计数/秒", digits: 0, series: [
        { key: "speed_cps", name: "实际转速", color: "#61e4bc" },
        { key: "target_cps", name: "目标转速", color: "#8daeff" },
    ] },
    current: { unit: "A", digits: 3, series: [
        { key: "current_a", name: "电流", color: "#61e4bc" },
    ] },
    temperature: { unit: "°C", digits: 2, series: [
        { key: "motor_temp_c", name: "电机外壳", color: "#ffc37c" },
        { key: "driver_temp_c", name: "驱动模块", color: "#8daeff" },
    ] },
    vibration: { unit: "g", digits: 3, series: [
        { key: "vibration_rms_g", name: "振动均方根", color: "#61e4bc" },
        { key: "vibration_peak_g", name: "振动峰值", color: "#8daeff" },
    ] },
};
const stateNames = { idle: "待机", running: "运行", fault: "故障锁存" };
const faultNames = new Map([
    [0, "正常"], [1, "初始化故障"], [2, "电源传感器异常"],
    [3, "过流"], [4, "母线电压异常"], [5, "编码器异常"],
    [6, "超速"], [7, "任务周期异常"], [8, "驱动输出异常"],
    [9, "温度数据异常"], [10, "振动数据异常"], [11, "电机过温"],
    [12, "驱动模块过温"], [13, "持续过载"], [14, "堵转"], [15, "异常振动"],
]);
const clock = new Intl.DateTimeFormat("zh-CN", { hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23" });
const tickClock = new Intl.DateTimeFormat("zh-CN", { hour: "2-digit", minute: "2-digit", hourCycle: "h23" });
const graphMinimumSpanMs = 30000;
const maxSeriesGapMs = 3500;

let live = { online: false, sample: null };
let liveRequest = null;
let commandPending = false;
let targetEdited = false;
let activeChart = "speed";
let samples = [];
let historyError = "";
let historyPending = true;
let historyRequest = 0;
let plot = null;

const formatValue = (value, digits) => Number.isFinite(value) ? value.toFixed(digits) : "—";
const formatWithUnit = (value, digits, unit) => Number.isFinite(value) ? `${formatValue(value, digits)}${unit}` : "—";

async function fetchJson(path, options = {}) {
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 5000);
    try {
        const response = await fetch(path, { cache: "no-store", ...options, signal: controller.signal });
        const payload = await response.json();
        if (!response.ok) {
            throw new Error(payload.message || payload.error || `请求失败（${response.status}）`);
        }
        return payload;
    } catch (error) {
        if (error.name === "AbortError" || error instanceof TypeError) {
            throw new Error("无法连接上位机服务");
        }
        if (error instanceof SyntaxError) {
            throw new Error("上位机服务返回了无法读取的数据");
        }
        throw error;
    } finally {
        clearTimeout(timeout);
    }
}

function setTag(id, label, state) {
    const element = byId(id);
    if (element.textContent !== label) element.textContent = label;
    if (element.dataset.state !== state) element.dataset.state = state;
}

function renderLive() {
    const sample = live.sample || {};
    const source = byId("source-mode");
    source.hidden = live.mode !== "demo";
    source.textContent = live.mode === "demo" ? "演示模式" : "";
    source.dataset.state = live.mode || "";
    setTag("connection", live.online ? "在线" : "离线", live.online ? "online" : "offline");
    setTag("motor-state", stateNames[sample.state] ?? "未知状态", sample.state ?? "waiting");

    const notice = byId("connection-detail");
    notice.hidden = live.online;
    const offlineLabel = live.sample ? "设备离线，显示最后一次采样。" : "设备离线，等待有效数据。";
    const noticeText = live.error ? `${offlineLabel} ${live.error}` : offlineLabel;
    if (notice.textContent !== noticeText) notice.textContent = noticeText;
    byId("metrics").dataset.stale = !live.online && Boolean(live.sample);

    const time = byId("sample-time");
    const timestamp = Date.parse(live.timestamp);
    time.textContent = Number.isFinite(timestamp) ? clock.format(timestamp) : "—";
    if (Number.isFinite(timestamp)) {
        time.dateTime = new Date(timestamp).toISOString();
        time.title = new Date(timestamp).toLocaleString("zh-CN");
    } else {
        time.removeAttribute("datetime");
        time.removeAttribute("title");
    }

    byId("speed-cps").textContent = formatValue(sample.speed_cps, 0);
    byId("target-cps").textContent = formatWithUnit(sample.target_cps, 0, " 计数/秒");
    byId("duty-pct").textContent = formatWithUnit(sample.duty_pct, 1, "%");
    byId("voltage-v").textContent = formatValue(sample.voltage_v, 2);
    byId("current-a").textContent = formatValue(sample.current_a, 3);
    byId("power-w").textContent = formatValue(sample.power_w, 2);
    byId("motor-temp-c").textContent = formatValue(sample.motor_temp_c, 1);
    byId("driver-temp-c").textContent = formatValue(sample.driver_temp_c, 1);
    byId("accel-x").textContent = formatValue(sample.accel_x, 0);
    byId("accel-y").textContent = formatValue(sample.accel_y, 0);
    byId("accel-z").textContent = formatValue(sample.accel_z, 0);
    byId("vibration-rms").textContent = formatValue(sample.vibration_rms_g, 3);
    byId("vibration-peak").textContent = formatValue(sample.vibration_peak_g, 3);

    const fault = byId("fault-text");
    const warning = sample.fault === 0 && sample.overload_warning;
    fault.textContent = warning ? "过载预警" :
        (Number.isInteger(sample.fault) ? (faultNames.get(sample.fault) ?? `故障码 ${sample.fault}`) : "未知");
    fault.dataset.fault = Boolean(warning || (Number.isInteger(sample.fault) && sample.fault !== 0));
    if (!targetEdited && sample.target_cps >= 600 && sample.target_cps <= 1200) {
        controls.target.value = sample.target_cps;
    }
    renderControls();
}

function renderControls() {
    const state = live.sample?.state;
    const canWrite = live.online && live.control_enabled;
    const canRun = canWrite && !commandPending && (state === "idle" || state === "running");
    controls.target.disabled = !canRun;
    controls.run.disabled = !canRun;
    controls.run.textContent = state === "running" ? "应用目标" : "启动";
    controls.stop.disabled = !canWrite || commandPending;
    controls.reset.disabled = !canWrite || commandPending || state !== "fault";
    const controlState = byId("control-state");
    if (!live.online) {
        controlState.textContent = "通信离线";
    } else if (!live.control_enabled) {
        controlState.textContent = "只读";
    } else {
        controlState.textContent = live.mode === "demo" ? "演示控制" : "可下发";
    }
}

function refreshLive() {
    if (!liveRequest) {
        liveRequest = fetchJson("/api/live")
            .then((payload) => { live = payload; })
            .catch((error) => { live = { ...live, online: false, error: error.message }; })
            .finally(() => { liveRequest = null; renderLive(); });
    }
    return liveRequest;
}

function commandResult(message, kind) {
    const result = byId("command-result");
    result.textContent = message;
    result.dataset.kind = kind;
}

async function sendCommand(action) {
    if (commandPending || !live.online || !live.control_enabled) return;
    const request = { action };
    const setsTarget = action === "run" || action === "set_target";
    if (setsTarget) {
        if (controls.run.disabled || !controls.target.reportValidity()) return;
        request.target_cps = controls.target.valueAsNumber;
    }
    commandPending = true;
    renderControls();
    commandResult("正在下发并确认设备状态…", "pending");
    try {
        const result = await fetchJson("/api/control", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(request),
        });
        commandResult(result.message || (result.ok ? "已确认设备状态" : "设备未确认"), result.ok ? "success" : "error");
        if (result.ok && setsTarget) targetEdited = false;
    } catch (error) {
        commandResult(error.message, "error");
    } finally {
        await refreshLive();
        commandPending = false;
        renderControls();
    }
}

function renderLegend() {
    const legend = byId("chart-legend");
    legend.replaceChildren();
    for (const series of charts[activeChart].series) {
        const label = document.createElement("span");
        const swatch = document.createElement("i");
        swatch.style.setProperty("--series-color", series.color);
        swatch.setAttribute("aria-hidden", "true");
        label.append(swatch, series.name);
        legend.append(label);
    }
}

function drawAxes(bounds, low, high, first, last, unit, digits) {
    context.font = "11px system-ui, sans-serif";
    context.fillStyle = "#a0b1c7";
    context.strokeStyle = "#314258";
    context.textAlign = "left";
    context.fillText(unit, bounds.left, 12);
    context.textAlign = "right";
    for (let i = 0; i <= 4; i += 1) {
        const y = bounds.top + (bounds.height * i) / 4;
        context.beginPath();
        context.moveTo(bounds.left, y);
        context.lineTo(bounds.left + bounds.width, y);
        context.stroke();
        if (low !== null) {
            const value = high - ((high - low) * i) / 4;
            context.fillText(value.toFixed(digits), bounds.left - 7, y + 4);
        }
    }
    if (first === null) return;
    const divisions = bounds.width > 440 ? 4 : 2;
    const timeFormat = last - first < 300000 ? clock : tickClock;
    context.textAlign = "center";
    for (let i = 0; i <= divisions; i += 1) {
        const fraction = i / divisions;
        const label = timeFormat.format(first + (last - first) * fraction);
        context.fillText(label, bounds.left + bounds.width * fraction, bounds.top + bounds.height + 19);
    }
}

function drawSeries(series, data, xFor, yFor) {
    context.lineWidth = 2;
    context.strokeStyle = series.color;
    context.fillStyle = series.color;
    context.beginPath();
    let previous = null;
    for (const row of data) {
        const value = row[series.key];
        if (!Number.isFinite(value)) {
            previous = null;
            continue;
        }
        const x = xFor(row.epoch);
        const y = yFor(value);
        if (previous === null || row.epoch - previous > maxSeriesGapMs) {
            context.moveTo(x + 1.5, y);
            context.arc(x, y, 1.5, 0, Math.PI * 2);
            context.moveTo(x, y);
        } else {
            context.lineTo(x, y);
        }
        previous = row.epoch;
    }
    context.stroke();
}

function drawChart() {
    const width = chart.clientWidth;
    const height = chart.clientHeight;
    const scale = window.devicePixelRatio || 1;
    chart.width = Math.round(width * scale);
    chart.height = Math.round(height * scale);
    chartTooltip.hidden = true;
    plot = null;
    if (!context || width < 95 || height < 65) return;
    context.setTransform(scale, 0, 0, scale, 0, 0);

    const config = charts[activeChart];
    const bounds = { left: 48, top: 24, width: width - 73, height: height - 49 };
    const values = samples.flatMap((row) => config.series.map(({ key }) => row[key]).filter(Number.isFinite));
    chartMessage.hidden = values.length > 0 && !historyError;
    byId("sample-count").textContent = values.length && !historyError ? `${samples.length} 个采样时刻` : "";
    if (!chartMessage.hidden) {
        chartMessage.textContent = historyError || (historyPending ? "正在读取历史数据…" : "所选时段暂无有效采样");
        drawAxes(bounds, null, null, null, null, config.unit, config.digits);
        return;
    }

    const last = Math.max(Date.now(), samples[samples.length - 1].epoch);
    const first = Math.min(samples[0].epoch, last - graphMinimumSpanMs);
    const minValue = Math.min(...values);
    const maxValue = Math.max(...values);
    const padding = Math.max((maxValue - minValue) * .12, Math.abs(maxValue) * .02, 2 * 10 ** -config.digits);
    const low = minValue - padding;
    const high = maxValue + padding;
    const xFor = (timestamp) => bounds.left + bounds.width * (timestamp - first) / (last - first);
    const yFor = (value) => bounds.top + bounds.height * (high - value) / (high - low);
    drawAxes(bounds, low, high, first, last, config.unit, config.digits);
    for (const series of config.series) drawSeries(series, samples, xFor, yFor);
    plot = { bounds, first, last, config };
}

async function refreshHistory(showLoading = false) {
    const request = ++historyRequest;
    if (showLoading) {
        historyPending = true;
        historyError = "";
        samples = [];
        drawChart();
    }
    try {
        const payload = await fetchJson(`/api/history?minutes=${historyWindow.value}`);
        if (request !== historyRequest) return;
        samples = payload.samples.map((row) => ({ ...row, epoch: Date.parse(row.timestamp) }))
            .filter((row) => Number.isFinite(row.epoch))
            .sort((a, b) => a.epoch - b.epoch);
        historyError = "";
    } catch (error) {
        if (request !== historyRequest) return;
        historyError = `历史数据暂时无法读取。${error.message}`;
    } finally {
        if (request === historyRequest) {
            historyPending = false;
            drawChart();
        }
    }
}

function inspectChart(event) {
    if (!plot) return;
    const { bounds, first, last, config } = plot;
    const x = event.clientX - chart.getBoundingClientRect().left;
    const epoch = first + (x - bounds.left) / bounds.width * (last - first);
    const nearest = samples.reduce((best, row) => (
        Math.abs(row.epoch - epoch) < Math.abs(best.epoch - epoch) ? row : best
    ));
    const lines = config.series.filter(({ key }) => Number.isFinite(nearest[key]))
        .map(({ name, key }) => `${name} ${formatWithUnit(nearest[key], config.digits, ` ${config.unit}`)}`);
    chartTooltip.hidden = x < bounds.left || x > bounds.left + bounds.width ||
        lines.length === 0 || Math.abs(nearest.epoch - epoch) > maxSeriesGapMs / 2;
    chartTooltip.textContent = [clock.format(nearest.epoch), ...lines].join("\n");
}

byId("motor-form").addEventListener("submit", (event) => {
    event.preventDefault();
    sendCommand(live.sample?.state === "running" ? "set_target" : "run");
});
controls.target.addEventListener("input", () => { targetEdited = true; });
controls.stop.addEventListener("click", () => { sendCommand("stop"); });
controls.reset.addEventListener("click", () => { sendCommand("reset"); });
historyWindow.addEventListener("change", () => refreshHistory(true));

const chartButtons = document.querySelectorAll("#chart-options button");
for (const button of chartButtons) {
    button.addEventListener("click", () => {
        activeChart = button.dataset.chart;
        for (const item of chartButtons) item.setAttribute("aria-pressed", item === button);
        renderLegend();
        drawChart();
    });
}

chart.addEventListener("pointermove", inspectChart);
chart.addEventListener("pointerleave", () => { chartTooltip.hidden = true; });
const observer = new ResizeObserver(drawChart);
observer.observe(byId("chart-area"));

renderLegend();
refreshLive();
refreshHistory(true);
setInterval(refreshLive, 1000);
setInterval(refreshHistory, 5000);
