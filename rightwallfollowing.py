import time
import threading
import lgpio
import spidev
from flask import Flask, request, render_template_string, jsonify
from gpiozero import DistanceSensor, LED

# ---------------------------------------------------------------------------
# HARDWARE PWM VOOR 360 GRADEN SERVO'S VIA LGPIO
#
# De Pi 5 heeft hardware PWM op GPIO 18 (PWM0) en GPIO 19 (PWM1).
# lgpio.tx_pwm(handle, gpio, freq_hz, duty_cycle_percent)
#
# Een 360 graden servo verwacht een 50 Hz PWM signaal:
#   ~1.0 ms puls  (duty= 5.0%) -> vol achteruit
#   ~1.5 ms puls  (duty= 7.5%) -> stop
#   ~2.0 ms puls  (duty=10.0%) -> vol vooruit
#
# Linker servo: vooruit > 7.5%
# Rechter servo gespiegeld gemonteerd: vooruit < 7.5%
# ---------------------------------------------------------------------------

PWM_FREQ = 50
GPIO_L = 19
GPIO_R = 18

STOP_DUTY = 7.5
BASE_DUTY_L = 9.2
BASE_DUTY_R = 5.8

MIN_DUTY = 5.0
MAX_DUTY = 10.0
MAX_CORRECTIE = 1.2

_h = lgpio.gpiochip_open(0)

# ---------------------------------------------------------------------------
# LIPO METING VIA MCP3008
#
# Let op: GPIO 18 is al bezet door de rechterservo. De originele LiPo-code
# gebruikte GPIO 18 voor de blauwe LED; hier staat blauw daarom op GPIO 16.
# Pas LED_BLUE_GPIO aan als je de LED op een andere vrije pin aansluit.
# ---------------------------------------------------------------------------

LIPO_CHANNEL = 0
VREF = 3.3
R1 = 33000.0
R2 = 10000.0

LED_RED_GPIO = 14
LED_GREEN_GPIO = 15
LED_BLUE_GPIO = 16

spi = spidev.SpiDev()
spi.open(0, 0)
spi.max_speed_hz = 1000000
spi.mode = 0

led_rood = LED(LED_RED_GPIO)
led_groen = LED(LED_GREEN_GPIO)
led_blauw = LED(LED_BLUE_GPIO)


def read_adc(ch: int) -> int:
    if ch < 0 or ch > 7:
        raise ValueError("MCP3008 kanaal moet tussen 0 en 7 liggen.")
    resp = spi.xfer2([1, (8 + ch) << 4, 0])
    value = ((resp[1] & 0x03) << 8) | resp[2]
    return value


def read_lipo_voltage() -> float:
    adc_value = read_adc(LIPO_CHANNEL)
    vout = (adc_value / 1023.0) * VREF
    vin = vout * (R1 + R2) / R2
    return vin


def leds_uit() -> None:
    led_rood.off()
    led_groen.off()
    led_blauw.off()


def lipo_status(voltage: float) -> str:
    if voltage > 12.0:
        return "hoog"
    if voltage < 10.5:
        return "laag"
    return "goed"


def set_lipo_leds(status: str) -> None:
    leds_uit()
    if status == "hoog":
        led_blauw.on()
    elif status == "laag":
        led_rood.on()
    else:
        led_groen.on()


# ---------------------------------------------------------------------------
# MOTOR AANSTURING
# ---------------------------------------------------------------------------

def _clamp_duty(duty: float) -> float:
    return max(MIN_DUTY, min(MAX_DUTY, duty))


def _set_pwm(gpio: int, duty: float) -> None:
    lgpio.tx_pwm(_h, gpio, PWM_FREQ, _clamp_duty(duty))


def set_motors(left_duty: float, right_duty: float) -> None:
    """Stel beide motoren in met duty-cycle procenten."""
    left_duty = _clamp_duty(left_duty)
    right_duty = _clamp_duty(right_duty)
    _set_pwm(GPIO_L, left_duty)
    _set_pwm(GPIO_R, right_duty)
    update_telemetry(left_duty=left_duty, right_duty=right_duty)


def stop_robot() -> None:
    set_motors(STOP_DUTY, STOP_DUTY)


def _duty(value: float) -> float:
    """Zet -1.0 tot +1.0 om naar duty-%."""
    return STOP_DUTY + value * 2.5


# ---------------------------------------------------------------------------
# SENSOREN
# ---------------------------------------------------------------------------

sensor_front = DistanceSensor(echo=24, trigger=23, max_distance=2.0)
sensor_left = DistanceSensor(echo=13, trigger=12, max_distance=2.0)
sensor_right = DistanceSensor(echo=27, trigger=17, max_distance=2.0)


def get_distances_cm():
    f = sensor_front.distance * 100
    l = sensor_left.distance * 100
    r = sensor_right.distance * 100
    update_telemetry(
        front_cm=f,
        left_cm=l,
        right_cm=r,
        wall_state=wall_state,
        heading=current_heading(),
        last_sensor_time=time.time(),
    )
    return f, l, r


# ---------------------------------------------------------------------------
# INSTELLINGEN
# ---------------------------------------------------------------------------

WALL_THRESHOLD_CLOSE = 4.0
OPENING_THRESHOLD = 12.0
WALL_VISIBLE = 20.0

KP = 0.15
TARGET_DISTANCE = 6.0

# 'right' = rechter muur volgen, 'left' = linker muur volgen.
wall_state = "right"

DIRECTIONS = ("north", "east", "south", "west")
robot_heading_idx = 0


def current_heading() -> str:
    return DIRECTIONS[robot_heading_idx]


def draai_heading(stappen: int) -> None:
    global robot_heading_idx
    robot_heading_idx = (robot_heading_idx + stappen) % len(DIRECTIONS)
    update_telemetry(heading=current_heading())


# ---------------------------------------------------------------------------
# GEDEELDE STATUS VOOR FLASK + ACHTERGRONDLUSSEN
# ---------------------------------------------------------------------------

stop_event = threading.Event()
telemetry_lock = threading.Lock()
telemetry = {
    "front_cm": None,
    "left_cm": None,
    "right_cm": None,
    "left_duty": STOP_DUTY,
    "right_duty": STOP_DUTY,
    "wall_state": wall_state,
    "heading": current_heading(),
    "action": "wachten",
    "p_error_cm": 0.0,
    "p_correction": 0.0,
    "correction_side": "-",
    "lipo_voltage": None,
    "lipo_status": "onbekend",
    "lipo_error": None,
    "lipo_updated_at": None,
    "last_sensor_time": None,
}


def update_telemetry(**updates) -> None:
    with telemetry_lock:
        telemetry.update(updates)


def get_status_snapshot() -> dict:
    with telemetry_lock:
        snapshot = dict(telemetry)

    snapshot.update(
        kp=KP,
        target_distance=TARGET_DISTANCE,
        base_duty_l=BASE_DUTY_L,
        base_duty_r=BASE_DUTY_R,
        wall_threshold_close=WALL_THRESHOLD_CLOSE,
        opening_threshold=OPENING_THRESHOLD,
        wall_visible=WALL_VISIBLE,
        pwm_freq=PWM_FREQ,
    )
    return snapshot


def set_action(action: str) -> None:
    update_telemetry(action=action, wall_state=wall_state, heading=current_heading())


def run_lipo_monitor() -> None:
    while not stop_event.is_set():
        try:
            voltage = read_lipo_voltage()
            status = lipo_status(voltage)
            set_lipo_leds(status)
            update_telemetry(
                lipo_voltage=round(voltage, 2),
                lipo_status=status,
                lipo_error=None,
                lipo_updated_at=time.time(),
            )
            print(f"LiPo voltage: {voltage:.2f} V")
        except Exception as exc:
            update_telemetry(lipo_error=str(exc), lipo_updated_at=time.time())
            print(f"LiPo fout: {exc}")

        stop_event.wait(1.0)

    leds_uit()
    try:
        spi.close()
    except Exception:
        pass


# ---------------------------------------------------------------------------
# FLASK WEB INTERFACE
# ---------------------------------------------------------------------------

app = Flask(__name__)

HTML_TEMPLATE = """
<!DOCTYPE html>
<html lang="nl">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Micromouse Dashboard</title>
    <style>
        :root {
            color-scheme: light;
            --bg: #f4f6f2;
            --panel: #ffffff;
            --ink: #17201c;
            --muted: #65736c;
            --line: #d8ded9;
            --accent: #167a5b;
            --blue: #2563eb;
            --red: #c24132;
            --amber: #b7791f;
            --track: #e6ebe7;
        }

        * {
            box-sizing: border-box;
        }

        body {
            margin: 0;
            min-height: 100vh;
            font-family: Arial, Helvetica, sans-serif;
            background: var(--bg);
            color: var(--ink);
        }

        header {
            display: flex;
            align-items: center;
            justify-content: space-between;
            gap: 16px;
            padding: 18px 24px;
            border-bottom: 1px solid var(--line);
            background: #fbfcfa;
        }

        h1 {
            margin: 0;
            font-size: clamp(22px, 3vw, 32px);
            font-weight: 800;
            letter-spacing: 0;
        }

        .status-pill {
            display: inline-flex;
            align-items: center;
            gap: 8px;
            min-height: 34px;
            padding: 6px 12px;
            border: 1px solid var(--line);
            border-radius: 8px;
            background: #fff;
            color: var(--muted);
            font-size: 14px;
            white-space: nowrap;
        }

        .dot {
            width: 10px;
            height: 10px;
            border-radius: 50%;
            background: var(--amber);
        }

        .dot.good {
            background: var(--accent);
        }

        .dot.low {
            background: var(--red);
        }

        .dot.high {
            background: var(--blue);
        }

        main {
            display: grid;
            grid-template-columns: minmax(0, 1.35fr) minmax(300px, 0.65fr);
            gap: 18px;
            width: min(1180px, 100%);
            margin: 0 auto;
            padding: 18px;
        }

        section {
            background: var(--panel);
            border: 1px solid var(--line);
            border-radius: 8px;
            padding: 16px;
        }

        .maze-panel {
            min-height: 520px;
        }

        .section-head {
            display: flex;
            justify-content: space-between;
            align-items: baseline;
            gap: 12px;
            margin-bottom: 12px;
        }

        h2 {
            margin: 0;
            font-size: 18px;
            letter-spacing: 0;
        }

        .small {
            color: var(--muted);
            font-size: 13px;
        }

        canvas {
            display: block;
            width: 100%;
            height: 450px;
            border: 1px solid var(--line);
            border-radius: 8px;
            background: #f9fbf8;
        }

        .side {
            display: grid;
            gap: 18px;
        }

        .metric-grid {
            display: grid;
            grid-template-columns: repeat(2, minmax(0, 1fr));
            gap: 10px;
        }

        .metric {
            min-height: 74px;
            padding: 12px;
            border: 1px solid var(--line);
            border-radius: 8px;
            background: #fbfcfa;
        }

        .metric label {
            display: block;
            margin-bottom: 8px;
            color: var(--muted);
            font-size: 12px;
            text-transform: uppercase;
        }

        .metric strong {
            display: block;
            font-size: 22px;
            line-height: 1.1;
        }

        .wide {
            grid-column: 1 / -1;
        }

        .voltage-line {
            display: flex;
            align-items: center;
            justify-content: space-between;
            gap: 12px;
            margin-bottom: 10px;
        }

        .voltage-value {
            font-size: 28px;
            font-weight: 800;
        }

        .bar {
            height: 14px;
            overflow: hidden;
            border-radius: 8px;
            background: var(--track);
        }

        .bar-fill {
            width: 0%;
            height: 100%;
            border-radius: inherit;
            background: var(--accent);
            transition: width 180ms ease, background 180ms ease;
        }

        .slider-row {
            display: grid;
            grid-template-columns: 1fr auto;
            gap: 12px;
            align-items: center;
            margin-top: 10px;
        }

        input[type="range"] {
            width: 100%;
            accent-color: var(--accent);
        }

        .kp-value {
            min-width: 76px;
            padding: 8px 10px;
            border: 1px solid var(--line);
            border-radius: 8px;
            background: #fbfcfa;
            font-weight: 800;
            text-align: right;
        }

        .fine-controls {
            display: grid;
            grid-template-columns: repeat(2, minmax(0, 1fr));
            gap: 10px;
            margin-top: 14px;
        }

        .field {
            display: grid;
            gap: 6px;
        }

        .field span {
            color: var(--muted);
            font-size: 12px;
            text-transform: uppercase;
        }

        input[type="number"] {
            width: 100%;
            min-height: 40px;
            padding: 8px 10px;
            border: 1px solid var(--line);
            border-radius: 8px;
            background: #fff;
            color: var(--ink);
            font-size: 16px;
        }

        .legend {
            display: flex;
            flex-wrap: wrap;
            gap: 8px;
            margin-top: 12px;
            color: var(--muted);
            font-size: 13px;
        }

        .legend-item {
            display: inline-flex;
            align-items: center;
            gap: 6px;
        }

        .swatch {
            width: 14px;
            height: 14px;
            border-radius: 4px;
            border: 1px solid var(--line);
        }

        .swatch.wall {
            background: #1f2937;
        }

        .swatch.open {
            background: #bfe8cd;
        }

        .swatch.robot {
            background: var(--blue);
        }

        @media (max-width: 860px) {
            header {
                align-items: flex-start;
                flex-direction: column;
            }

            main {
                grid-template-columns: 1fr;
                padding: 12px;
            }

            canvas {
                height: 360px;
            }
        }
    </style>
</head>
<body>
    <header>
        <div>
            <h1>Micromouse Dashboard</h1>
            <div class="small">Live doolhofbeeld, LiPo-spanning en P-regelaar</div>
        </div>
        <div class="status-pill">
            <span id="lipoDot" class="dot"></span>
            <span id="statusText">Wachten op data</span>
        </div>
    </header>

    <main>
        <section class="maze-panel">
            <div class="section-head">
                <h2>Doolhofbeeld</h2>
                <span class="small" id="headingText">Richting: -</span>
            </div>
            <canvas id="mazeCanvas"></canvas>
            <div class="legend">
                <span class="legend-item"><span class="swatch wall"></span> muur</span>
                <span class="legend-item"><span class="swatch open"></span> opening</span>
                <span class="legend-item"><span class="swatch robot"></span> robot</span>
            </div>
        </section>

        <div class="side">
            <section>
                <div class="section-head">
                    <h2>LiPo</h2>
                    <span class="small" id="lipoState">onbekend</span>
                </div>
                <div class="voltage-line">
                    <span class="voltage-value" id="voltageValue">-- V</span>
                    <span class="small" id="lipoUpdated">--</span>
                </div>
                <div class="bar"><div class="bar-fill" id="voltageFill"></div></div>
                <div class="small" id="lipoError"></div>
            </section>

            <section>
                <div class="section-head">
                    <h2>Afstelling</h2>
                    <span class="small">P-waarde</span>
                </div>
                <div class="slider-row">
                    <input id="kpSlider" type="range" min="0" max="0.5" step="0.005" value="{{ kp }}">
                    <span id="kpValue" class="kp-value">{{ "%.3f"|format(kp) }}</span>
                </div>
                <div class="fine-controls">
                    <label class="field">
                        <span>Doelafstand cm</span>
                        <input id="targetInput" type="number" min="1" max="30" step="0.1" value="{{ target }}">
                    </label>
                    <label class="field">
                        <span>Basis links</span>
                        <input id="baseLeftInput" type="number" min="5" max="10" step="0.01" value="{{ base_l }}">
                    </label>
                    <label class="field">
                        <span>Basis rechts</span>
                        <input id="baseRightInput" type="number" min="5" max="10" step="0.01" value="{{ base_r }}">
                    </label>
                    <div class="metric">
                        <label>Correctie</label>
                        <strong id="correctionValue">--</strong>
                    </div>
                </div>
            </section>

            <section>
                <div class="section-head">
                    <h2>Telemetrie</h2>
                    <span class="small" id="actionText">actie: -</span>
                </div>
                <div class="metric-grid">
                    <div class="metric">
                        <label>Voor</label>
                        <strong id="frontValue">-- cm</strong>
                    </div>
                    <div class="metric">
                        <label>Links</label>
                        <strong id="leftValue">-- cm</strong>
                    </div>
                    <div class="metric">
                        <label>Rechts</label>
                        <strong id="rightValue">-- cm</strong>
                    </div>
                    <div class="metric">
                        <label>Wall state</label>
                        <strong id="wallStateValue">--</strong>
                    </div>
                    <div class="metric wide">
                        <label>Motor duty</label>
                        <strong id="motorValue">--</strong>
                    </div>
                </div>
            </section>
        </div>
    </main>

    <script>
        const canvas = document.getElementById("mazeCanvas");
        const ctx = canvas.getContext("2d");
        const kpSlider = document.getElementById("kpSlider");
        const kpValue = document.getElementById("kpValue");
        const targetInput = document.getElementById("targetInput");
        const baseLeftInput = document.getElementById("baseLeftInput");
        const baseRightInput = document.getElementById("baseRightInput");

        let saveTimer = null;
        let lastStatus = null;
        let sliderTouchedUntil = 0;

        function clamp(value, min, max) {
            return Math.max(min, Math.min(max, value));
        }

        function isNumber(value) {
            return typeof value === "number" && Number.isFinite(value);
        }

        function cmText(value) {
            return isNumber(value) ? `${value.toFixed(1)} cm` : "-- cm";
        }

        function pctText(value) {
            return isNumber(value) ? `${value.toFixed(2)}%` : "--";
        }

        function statusClass(status) {
            if (status === "goed") return "good";
            if (status === "laag") return "low";
            if (status === "hoog") return "high";
            return "";
        }

        function queueSettings(payload) {
            window.clearTimeout(saveTimer);
            saveTimer = window.setTimeout(() => sendSettings(payload), 120);
        }

        async function sendSettings(payload) {
            try {
                const response = await fetch("/api/settings", {
                    method: "POST",
                    headers: { "Content-Type": "application/json" },
                    body: JSON.stringify(payload),
                });
                if (!response.ok) {
                    throw new Error(`HTTP ${response.status}`);
                }
            } catch (error) {
                document.getElementById("statusText").textContent = `Update fout: ${error.message}`;
            }
        }

        kpSlider.addEventListener("input", () => {
            sliderTouchedUntil = Date.now() + 1000;
            const kp = Number(kpSlider.value);
            kpValue.textContent = kp.toFixed(3);
            queueSettings({ kp });
        });

        for (const input of [targetInput, baseLeftInput, baseRightInput]) {
            input.addEventListener("change", () => {
                queueSettings({
                    target_distance: Number(targetInput.value),
                    base_duty_l: Number(baseLeftInput.value),
                    base_duty_r: Number(baseRightInput.value),
                });
            });
        }

        function setText(id, text) {
            document.getElementById(id).textContent = text;
        }

        function updatePanels(status) {
            setText("frontValue", cmText(status.front_cm));
            setText("leftValue", cmText(status.left_cm));
            setText("rightValue", cmText(status.right_cm));
            setText("wallStateValue", status.wall_state || "--");
            setText("actionText", `actie: ${status.action || "-"}`);
            setText("headingText", `Richting: ${status.heading || "-"}`);
            setText("motorValue", `L ${pctText(status.left_duty)} | R ${pctText(status.right_duty)}`);
            setText("correctionValue", isNumber(status.p_correction) ? status.p_correction.toFixed(3) : "--");

            if (Date.now() > sliderTouchedUntil && isNumber(status.kp)) {
                kpSlider.value = status.kp;
                kpValue.textContent = status.kp.toFixed(3);
            }

            if (isNumber(status.target_distance)) targetInput.value = status.target_distance.toFixed(1);
            if (isNumber(status.base_duty_l)) baseLeftInput.value = status.base_duty_l.toFixed(2);
            if (isNumber(status.base_duty_r)) baseRightInput.value = status.base_duty_r.toFixed(2);

            const voltage = status.lipo_voltage;
            setText("voltageValue", isNumber(voltage) ? `${voltage.toFixed(2)} V` : "-- V");
            setText("lipoState", status.lipo_status || "onbekend");
            setText("statusText", `LiPo: ${status.lipo_status || "onbekend"}`);
            setText("lipoUpdated", status.lipo_updated_at ? "live" : "--");
            setText("lipoError", status.lipo_error ? `Fout: ${status.lipo_error}` : "");

            const dot = document.getElementById("lipoDot");
            dot.className = `dot ${statusClass(status.lipo_status)}`;

            const fill = document.getElementById("voltageFill");
            const percent = isNumber(voltage) ? clamp(((voltage - 9.5) / (12.6 - 9.5)) * 100, 0, 100) : 0;
            fill.style.width = `${percent}%`;
            fill.style.background = status.lipo_status === "laag"
                ? "var(--red)"
                : status.lipo_status === "hoog"
                    ? "var(--blue)"
                    : "var(--accent)";
        }

        function sideKind(distance, status) {
            if (!isNumber(distance)) return "unknown";
            if (distance > status.opening_threshold) return "open";
            if (distance <= status.wall_threshold_close) return "close";
            return "wall";
        }

        function drawMaze(status) {
            const dpr = window.devicePixelRatio || 1;
            const width = canvas.clientWidth;
            const height = canvas.clientHeight;
            canvas.width = Math.round(width * dpr);
            canvas.height = Math.round(height * dpr);
            ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
            ctx.clearRect(0, 0, width, height);

            const cell = Math.min(width, height) / 5.4;
            const cx = width / 2;
            const cy = height / 2 + 10;
            const x = cx - cell / 2;
            const y = cy - cell / 2;

            ctx.lineWidth = 1;
            ctx.strokeStyle = "#d8ded9";
            for (let gx = x - cell * 2; gx <= x + cell * 3; gx += cell) {
                ctx.beginPath();
                ctx.moveTo(gx, y - cell * 2);
                ctx.lineTo(gx, y + cell * 3);
                ctx.stroke();
            }
            for (let gy = y - cell * 2; gy <= y + cell * 3; gy += cell) {
                ctx.beginPath();
                ctx.moveTo(x - cell * 2, gy);
                ctx.lineTo(x + cell * 3, gy);
                ctx.stroke();
            }

            drawPassage(x, y, cell, "front", sideKind(status.front_cm, status));
            drawPassage(x, y, cell, "left", sideKind(status.left_cm, status));
            drawPassage(x, y, cell, "right", sideKind(status.right_cm, status));

            ctx.fillStyle = "#ffffff";
            ctx.strokeStyle = "#aeb8b1";
            ctx.lineWidth = 2;
            ctx.fillRect(x, y, cell, cell);
            ctx.strokeRect(x, y, cell, cell);

            drawWall(x, y, cell, "front", sideKind(status.front_cm, status));
            drawWall(x, y, cell, "left", sideKind(status.left_cm, status));
            drawWall(x, y, cell, "right", sideKind(status.right_cm, status));
            drawUnknownBack(x, y, cell);
            drawRobot(cx, cy, cell * 0.32);
            drawSensorRay(cx, cy, cell, "front", status.front_cm, status);
            drawSensorRay(cx, cy, cell, "left", status.left_cm, status);
            drawSensorRay(cx, cy, cell, "right", status.right_cm, status);
        }

        function drawPassage(x, y, cell, side, kind) {
            if (kind !== "open") return;
            ctx.fillStyle = "#bfe8cd";
            if (side === "front") ctx.fillRect(x + cell * 0.18, y - cell, cell * 0.64, cell);
            if (side === "left") ctx.fillRect(x - cell, y + cell * 0.18, cell, cell * 0.64);
            if (side === "right") ctx.fillRect(x + cell, y + cell * 0.18, cell, cell * 0.64);
        }

        function drawWall(x, y, cell, side, kind) {
            if (kind === "open") {
                ctx.strokeStyle = "#79c895";
                ctx.lineWidth = 3;
                ctx.setLineDash([8, 7]);
            } else {
                ctx.strokeStyle = kind === "close" ? "#c24132" : "#1f2937";
                ctx.lineWidth = kind === "close" ? 8 : 6;
                ctx.setLineDash([]);
            }

            ctx.beginPath();
            if (side === "front") {
                ctx.moveTo(x, y);
                ctx.lineTo(x + cell, y);
            }
            if (side === "left") {
                ctx.moveTo(x, y);
                ctx.lineTo(x, y + cell);
            }
            if (side === "right") {
                ctx.moveTo(x + cell, y);
                ctx.lineTo(x + cell, y + cell);
            }
            ctx.stroke();
            ctx.setLineDash([]);
        }

        function drawUnknownBack(x, y, cell) {
            ctx.strokeStyle = "#aeb8b1";
            ctx.lineWidth = 3;
            ctx.setLineDash([5, 8]);
            ctx.beginPath();
            ctx.moveTo(x, y + cell);
            ctx.lineTo(x + cell, y + cell);
            ctx.stroke();
            ctx.setLineDash([]);
        }

        function drawRobot(cx, cy, size) {
            ctx.fillStyle = "#2563eb";
            ctx.beginPath();
            ctx.moveTo(cx, cy - size);
            ctx.lineTo(cx - size * 0.82, cy + size * 0.72);
            ctx.lineTo(cx + size * 0.82, cy + size * 0.72);
            ctx.closePath();
            ctx.fill();

            ctx.fillStyle = "#ffffff";
            ctx.beginPath();
            ctx.arc(cx, cy, size * 0.16, 0, Math.PI * 2);
            ctx.fill();
        }

        function drawSensorRay(cx, cy, cell, side, distance, status) {
            if (!isNumber(distance)) return;

            const length = clamp(distance / 32, 0.2, 1.6) * cell;
            let endX = cx;
            let endY = cy;
            if (side === "front") endY -= length;
            if (side === "left") endX -= length;
            if (side === "right") endX += length;

            const kind = sideKind(distance, status);
            ctx.strokeStyle = kind === "open" ? "#167a5b" : kind === "close" ? "#c24132" : "#b7791f";
            ctx.lineWidth = 2;
            ctx.beginPath();
            ctx.moveTo(cx, cy);
            ctx.lineTo(endX, endY);
            ctx.stroke();

            ctx.fillStyle = "#17201c";
            ctx.font = "12px Arial";
            ctx.textAlign = "center";
            const labelX = side === "left" ? endX - 18 : side === "right" ? endX + 18 : endX;
            const labelY = side === "front" ? endY - 10 : endY + 4;
            ctx.fillText(`${distance.toFixed(0)} cm`, labelX, labelY);
        }

        async function pollStatus() {
            try {
                const response = await fetch("/api/status");
                if (!response.ok) {
                    throw new Error(`HTTP ${response.status}`);
                }
                const status = await response.json();
                lastStatus = status;
                updatePanels(status);
                drawMaze(status);
            } catch (error) {
                setText("statusText", `Geen verbinding: ${error.message}`);
                if (lastStatus) drawMaze(lastStatus);
            }
        }

        window.addEventListener("resize", () => {
            if (lastStatus) drawMaze(lastStatus);
        });

        pollStatus();
        window.setInterval(pollStatus, 500);
    </script>
</body>
</html>
"""


@app.route("/", methods=["GET"])
def index():
    return render_template_string(
        HTML_TEMPLATE,
        kp=KP,
        target=TARGET_DISTANCE,
        base_l=BASE_DUTY_L,
        base_r=BASE_DUTY_R,
    )


@app.route("/api/status", methods=["GET"])
def api_status():
    return jsonify(get_status_snapshot())


def _float_from_payload(payload, key: str, fallback: float, low: float, high: float) -> float:
    if key not in payload:
        return fallback
    value = float(payload.get(key))
    return max(low, min(high, value))


@app.route("/api/settings", methods=["POST"])
def api_settings():
    global KP, TARGET_DISTANCE, BASE_DUTY_L, BASE_DUTY_R

    payload = request.get_json(silent=True) if request.is_json else request.form
    payload = payload or {}

    try:
        KP = _float_from_payload(payload, "kp", KP, 0.0, 1.0)
        TARGET_DISTANCE = _float_from_payload(payload, "target_distance", TARGET_DISTANCE, 1.0, 30.0)
        BASE_DUTY_L = _float_from_payload(payload, "base_duty_l", BASE_DUTY_L, MIN_DUTY, MAX_DUTY)
        BASE_DUTY_R = _float_from_payload(payload, "base_duty_r", BASE_DUTY_R, MIN_DUTY, MAX_DUTY)
        print(
            f"Flask update -> KP={KP}, TARGET={TARGET_DISTANCE} cm, "
            f"BASE_L={BASE_DUTY_L}%, BASE_R={BASE_DUTY_R}%"
        )
    except (TypeError, ValueError):
        return jsonify({"ok": False, "error": "Ongeldige waarde."}), 400

    return jsonify({"ok": True, "status": get_status_snapshot()})


def run_flask():
    app.run(host="0.0.0.0", port=5000, debug=False, use_reloader=False)


# ---------------------------------------------------------------------------
# P-REGELAAR BIJSTURING
# ---------------------------------------------------------------------------

def p_correctie(afstand: float, kant: str) -> None:
    """
    Corrigeer ten opzichte van de gekozen muur.

    Belangrijk: de rechterservo is gespiegeld. Daardoor betekent een hogere
    duty-cycle links sneller vooruit, maar rechts juist langzamer vooruit.

    Dus:
    - rechter muur volgen: dezelfde correctie bij beide duty-cycles optellen
    - linker muur volgen: dezelfde correctie van beide duty-cycles aftrekken
    """
    fout = afstand - TARGET_DISTANCE
    correctie = KP * fout
    correctie = max(-MAX_CORRECTIE, min(MAX_CORRECTIE, correctie))
    update_telemetry(p_error_cm=fout, p_correction=correctie, correction_side=kant)

    if kant == "right":
        left_duty = BASE_DUTY_L + correctie
        right_duty = BASE_DUTY_R + correctie
    elif kant == "left":
        left_duty = BASE_DUTY_L - correctie
        right_duty = BASE_DUTY_R - correctie
    else:
        set_motors(BASE_DUTY_L, BASE_DUTY_R)
        return

    set_motors(left_duty, right_duty)


# ---------------------------------------------------------------------------
# VOORUIT MET P-CORRECTIE
# ---------------------------------------------------------------------------

def vooruit_met_correctie(l: float, r: float) -> None:
    """Rij rechtdoor en kies de referentiemuur op basis van wall_state."""
    set_action("vooruit")
    if wall_state == "right":
        if r <= WALL_VISIBLE:
            p_correctie(r, "right")
        else:
            update_telemetry(p_error_cm=0.0, p_correction=0.0, correction_side="-")
            set_motors(BASE_DUTY_L, BASE_DUTY_R)
    else:
        if l <= WALL_VISIBLE:
            p_correctie(l, "left")
        else:
            update_telemetry(p_error_cm=0.0, p_correction=0.0, correction_side="-")
            set_motors(BASE_DUTY_L, BASE_DUTY_R)


# ---------------------------------------------------------------------------
# BLINDE STABILISATIE NA BOCHT
# ---------------------------------------------------------------------------

def blinde_stabilisatie(doel_muur: str, duur: float = 1.0) -> None:
    start = time.time()
    set_action(f"stabiliseren op {doel_muur}")
    while time.time() - start < duur:
        _f, l, r = get_distances_cm()
        if doel_muur == "links":
            if l <= WALL_VISIBLE:
                p_correctie(l, "left")
            else:
                set_motors(BASE_DUTY_L, BASE_DUTY_R)
        else:
            if r <= WALL_VISIBLE:
                p_correctie(r, "right")
            else:
                set_motors(BASE_DUTY_L, BASE_DUTY_R)
        time.sleep(0.01)


# ---------------------------------------------------------------------------
# BOCHT ACTIES
# ---------------------------------------------------------------------------

def rij_tot_voorafstand(max_duur: float = 2.0, afstand_cm: float = 6.0) -> None:
    """Rij vooruit tot de voorafstand klein genoeg is, met timeout."""
    start = time.time()
    f, _l, _r = get_distances_cm()
    while (f > afstand_cm or f == 200) and time.time() - start < max_duur:
        set_action("naar voorafstand")
        set_motors(BASE_DUTY_L, BASE_DUTY_R)
        time.sleep(0.01)
        f, _l, _r = get_distances_cm()


def draai_rechts() -> None:
    global wall_state
    set_action("rechterbocht")
    print("Actie: Rechterbocht")

    f, _l, _r = get_distances_cm()
    if f < 25.0:
        print("  Muur voor ons -> rijden tot 6 cm...")
        rij_tot_voorafstand(afstand_cm=6.0)
    else:
        set_motors(BASE_DUTY_L, BASE_DUTY_R)
        time.sleep(0.25)

    stop_robot()
    time.sleep(0.1)

    # Rechts draaien: links vooruit, rechts achteruit.
    set_motors(_duty(1.0), _duty(1.0))
    time.sleep(0.58)
    draai_heading(1)

    wall_state = "left"
    print(f"  wall_state -> '{wall_state}'")
    update_telemetry(wall_state=wall_state)
    blinde_stabilisatie("links", duur=1.0)
    stop_robot()


def draai_links() -> None:
    global wall_state
    set_action("linkerbocht")
    print("Actie: Linkerbocht")

    # Links draaien: links achteruit, rechts vooruit.
    set_motors(_duty(-1.0), _duty(-1.0))
    time.sleep(0.58)
    draai_heading(-1)

    wall_state = "right"
    print(f"  wall_state -> '{wall_state}'")
    update_telemetry(wall_state=wall_state)
    blinde_stabilisatie("rechts", duur=1.0)
    stop_robot()


def draai_180() -> None:
    global wall_state
    set_action("u-turn")
    print("Actie: U-turn")

    set_motors(_duty(1.0), _duty(1.0))
    time.sleep(1.15)
    draai_heading(2)

    wall_state = "right" if wall_state == "left" else "left"
    print(f"  wall_state na U-turn -> '{wall_state}'")
    update_telemetry(wall_state=wall_state)

    set_motors(BASE_DUTY_L, BASE_DUTY_R)
    time.sleep(0.3)
    stop_robot()


# ---------------------------------------------------------------------------
# MAIN
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    lgpio.gpio_claim_output(_h, GPIO_L)
    lgpio.gpio_claim_output(_h, GPIO_R)
    stop_robot()
    print(f"Hardware PWM geinitialiseerd: GPIO{GPIO_L} (L) & GPIO{GPIO_R} (R) @ {PWM_FREQ} Hz")

    flask_thread = threading.Thread(target=run_flask, daemon=True)
    flask_thread.start()

    lipo_thread = threading.Thread(target=run_lipo_monitor, daemon=True)
    lipo_thread.start()

    print("Webinterface: http://<IP>:5000")

    try:
        print(
            f"Micromouse gestart | wall_state='{wall_state}' | "
            f"KP={KP} | TARGET={TARGET_DISTANCE} cm"
        )

        while True:
            f, l, r = get_distances_cm()
            print(f"Distances - F: {f:.1f}, L: {l:.1f}, R: {r:.1f} | Wall State: {wall_state}")

            if r > OPENING_THRESHOLD:
                draai_rechts()
                continue
            if f > WALL_THRESHOLD_CLOSE:
                vooruit_met_correctie(l, r)
            elif l > OPENING_THRESHOLD:
                draai_links()
            else:
                draai_180()

            time.sleep(0.01)

    except KeyboardInterrupt:
        print("\nGestopt door gebruiker.")
    finally:
        stop_event.set()
        stop_robot()
        lipo_thread.join(timeout=2.0)
        lgpio.gpiochip_close(_h)
        print("GPIO vrijgegeven.")
