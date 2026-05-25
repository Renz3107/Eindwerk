import time
import threading
import lgpio
from flask import Flask, request, render_template_string
from gpiozero import DistanceSensor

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

# Gebruik liever niet continu exact 10/5 als basissnelheid als je heel soepel
# wilt regelen. Met 10/5 kan de correctie nog werken, maar vaak alleen door
# een wiel af te remmen omdat de andere kant al op maximum zit.
BASE_DUTY_L = 9.2
BASE_DUTY_R = 5.8

MIN_DUTY = 5.0
MAX_DUTY = 10.0
MAX_CORRECTIE = 1.2

_h = lgpio.gpiochip_open(0)

# ---------------------------------------------------------------------------
# MOTOR AANSTURING
# ---------------------------------------------------------------------------

def _clamp_duty(duty: float) -> float:
    return max(MIN_DUTY, min(MAX_DUTY, duty))


def _set_pwm(gpio: int, duty: float) -> None:
    lgpio.tx_pwm(_h, gpio, PWM_FREQ, _clamp_duty(duty))


def set_motors(left_duty: float, right_duty: float) -> None:
    """Stel beide motoren in met duty-cycle procenten."""
    _set_pwm(GPIO_L, left_duty)
    _set_pwm(GPIO_R, right_duty)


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
wall_state = 'right'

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
    <title>Micromouse Tuner</title>
    <style>
        body { font-family: Arial, sans-serif; text-align: center; margin-top: 50px; }
        input[type=number] { padding: 10px; font-size: 16px; width: 120px; }
        button { padding: 10px 20px; font-size: 16px; cursor: pointer; margin-top: 10px; }
        label { display: inline-block; width: 220px; text-align: right; margin-right: 10px; }
    </style>
</head>
<body>
    <h1>Micromouse Tuner</h1>
    <p>Kp: <strong>{{ kp }}</strong> &nbsp;|&nbsp;
       Doelafstand: <strong>{{ target }}</strong> cm &nbsp;|&nbsp;
       Wall state: <strong>{{ ws }}</strong></p>
    <form method="POST">
        <p><label>Kp (P-gain, duty%/cm):</label>
           <input type="number" step="0.001" name="kp" value="{{ kp }}"></p>
        <p><label>Doelafstand (cm):</label>
           <input type="number" step="0.1" name="target" value="{{ target }}"></p>
        <p><label>Base duty Links (%):</label>
           <input type="number" step="0.01" name="base_l" value="{{ base_l }}"></p>
        <p><label>Base duty Rechts (%):</label>
           <input type="number" step="0.01" name="base_r" value="{{ base_r }}"></p>
        <button type="submit">Update</button>
    </form>
</body>
</html>
"""


@app.route('/', methods=['GET', 'POST'])
def index():
    global KP, TARGET_DISTANCE, BASE_DUTY_L, BASE_DUTY_R

    if request.method == 'POST':
        try:
            KP = float(request.form.get('kp', KP))
            TARGET_DISTANCE = float(request.form.get('target', TARGET_DISTANCE))
            BASE_DUTY_L = float(request.form.get('base_l', BASE_DUTY_L))
            BASE_DUTY_R = float(request.form.get('base_r', BASE_DUTY_R))
            print(
                f"Flask update -> KP={KP}, TARGET={TARGET_DISTANCE} cm, "
                f"BASE_L={BASE_DUTY_L}%, BASE_R={BASE_DUTY_R}%"
            )
        except ValueError:
            pass

    return render_template_string(
        HTML_TEMPLATE,
        kp=KP,
        target=TARGET_DISTANCE,
        base_l=BASE_DUTY_L,
        base_r=BASE_DUTY_R,
        ws=wall_state,
    )


def run_flask():
    app.run(host='0.0.0.0', port=5000, debug=False, use_reloader=False)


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

    if kant == 'right':
        left_duty = BASE_DUTY_L + correctie
        right_duty = BASE_DUTY_R + correctie
    elif kant == 'left':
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
    if wall_state == 'right':
        if r <= WALL_VISIBLE:
            p_correctie(r, 'right')
        else:
            set_motors(BASE_DUTY_L, BASE_DUTY_R)
    else:
        if l <= WALL_VISIBLE:
            p_correctie(l, 'left')
        else:
            set_motors(BASE_DUTY_L, BASE_DUTY_R)


# ---------------------------------------------------------------------------
# BLINDE STABILISATIE NA BOCHT
# ---------------------------------------------------------------------------

def blinde_stabilisatie(doel_muur: str, duur: float = 1.0) -> None:
    start = time.time()
    while time.time() - start < duur:
        _f, l, r = get_distances_cm()
        if doel_muur == 'links':
            if l <= WALL_VISIBLE:
                p_correctie(l, 'left')
            else:
                set_motors(BASE_DUTY_L, BASE_DUTY_R)
        else:
            if r <= WALL_VISIBLE:
                p_correctie(r, 'right')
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
    while f > afstand_cm and time.time() - start < max_duur:
        set_motors(BASE_DUTY_L, BASE_DUTY_R)
        time.sleep(0.01)
        f, _l, _r = get_distances_cm()


def draai_rechts() -> None:
    global wall_state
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

    wall_state = 'left'
    print(f"  wall_state -> '{wall_state}'")
    blinde_stabilisatie('links', duur=1.0)
    stop_robot()


def draai_links() -> None:
    global wall_state
    print("Actie: Linkerbocht")

    # Links draaien: links achteruit, rechts vooruit.
    set_motors(_duty(-1.0), _duty(-1.0))
    time.sleep(0.58)

    wall_state = 'right'
    print(f"  wall_state -> '{wall_state}'")
    blinde_stabilisatie('rechts', duur=1.0)
    stop_robot()


def draai_180() -> None:
    global wall_state
    print("Actie: U-turn")

    set_motors(_duty(1.0), _duty(1.0))
    time.sleep(1.15)

    wall_state = 'right' if wall_state == 'left' else 'left'
    print(f"  wall_state na U-turn -> '{wall_state}'")

    set_motors(BASE_DUTY_L, BASE_DUTY_R)
    time.sleep(0.3)
    stop_robot()


# ---------------------------------------------------------------------------
# MAIN
# ---------------------------------------------------------------------------

if __name__ == '__main__':
    lgpio.gpio_claim_output(_h, GPIO_L)
    lgpio.gpio_claim_output(_h, GPIO_R)
    stop_robot()
    print(f"Hardware PWM geinitialiseerd: GPIO{GPIO_L} (L) & GPIO{GPIO_R} (R) @ {PWM_FREQ} Hz")

    flask_thread = threading.Thread(target=run_flask, daemon=True)
    flask_thread.start()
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
        stop_robot()
        lgpio.gpiochip_close(_h)
        print("GPIO vrijgegeven.")
