import spidev
import sys
import termios
import tty
import signal
import threading
from time import sleep
from gpiozero import Motor, RGBLED, DistanceSensor

# ==================================================
# --- Motorconfiguratie ---
# ==================================================
motor_links = Motor(forward=21, backward=20)
motor_rechts = Motor(forward=6, backward=5)

# ==================================================
# --- RGB LED setup (common cathode) ---
# ==================================================
led = RGBLED(red=14, green=15, blue=18)

# ==================================================
# --- Ultrasone sensoren ---
# ==================================================
sensor_voor = DistanceSensor(echo=13, trigger=12, max_distance=2)
sensor_links = DistanceSensor(echo=24, trigger=23, max_distance=2)
sensor_rechts = DistanceSensor(echo=27, trigger=17, max_distance=2)

# ==================================================
# --- SPI setup MCP3008 (LiPo meting) ---
# ==================================================
spi = spidev.SpiDev()
spi.open(0, 0)
spi.max_speed_hz = 1000000
spi.mode = 0
channel = 0

def read_adc(ch):
    resp = spi.xfer2([1, (8 + ch) << 4, 0])
    value = ((resp[1] & 0x03) << 8) | resp[2]
    return value

# Spanningsdeler constanten
Vref = 3.3
R1 = 33000
R2 = 10000

def read_lipo_voltage():
    adc_value = read_adc(channel)
    Vout = (adc_value / 1023.0) * Vref
    Vin = Vout * (R1 + R2) / R2
    return Vin

def update_led(voltage):
    """Update LED kleur afhankelijk van LiPo spanning"""
    if voltage < 10.5:
        led.color = (1, 0, 0)       # rood
    elif voltage < 12.0:
        led.color = (1, 0.5, 0)     # oranje
    else:
        led.color = (0, 1, 0)       # groen

# ==================================================
# --- Instellingen ---
# ==================================================
SNELHEID = 1
BOCHT_SNELHEID = 0.7

# ==================================================
# --- Functies ---
# ==================================================
def stop_all():
    motor_links.stop()
    motor_rechts.stop()

def getch():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
    except KeyboardInterrupt:
        stop_all()
        raise
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch

def handle_exit(sig, frame):
    print("\n⏹️  Programma gestopt (Ctrl+C).")
    stop_all()
    spi.close()
    led.off()
    sys.exit(0)

signal.signal(signal.SIGINT, handle_exit)

# ==================================================
# --- Thread om continu spanning te tonen ---
# ==================================================
def monitor():
    while True:
        voltage = read_lipo_voltage()
        update_led(voltage)
        afstand_v = sensor_voor.distance * 100
        afstand_l = sensor_links.distance * 100
        afstand_r = sensor_rechts.distance * 100
        print(
            f"\rLiPo: {voltage:.2f} V | "
            f"L: {afstand_l:.1f} cm | "
            f"V: {afstand_v:.1f} cm | "
            f"R: {afstand_r:.1f} cm",
            end=""
        )
        sleep(0.5)

thread = threading.Thread(target=monitor, daemon=True)
thread.start()

print("Besturing gestart. Gebruik:")
print("Z = vooruit | S = achteruit | Q = links | D = rechts | Spatie = stop | X = afsluiten\n")

# ==================================================
# --- Hoofdlus: toetsen lezen ---
# ==================================================
try:
    while True:
        key = getch().lower()

        if key == 'z':
            motor_links.forward(SNELHEID)
            motor_rechts.forward(SNELHEID)

        elif key == 's':
            motor_links.backward(SNELHEID)
            motor_rechts.backward(SNELHEID)

        elif key == 'q':  # draai links
            motor_links.backward(BOCHT_SNELHEID)
            motor_rechts.forward(BOCHT_SNELHEID)

        elif key == 'd':  # draai rechts
            motor_links.forward(BOCHT_SNELHEID)
            motor_rechts.backward(BOCHT_SNELHEID)

        elif key == ' ':
            stop_all()

        elif key == 'x':
            print("\n⏹️  Programma afgesloten.")
            stop_all()
            spi.close()
            led.off()
            sys.exit(0)

        else:
            stop_all()

except Exception as e:
    stop_all()
    spi.close()
    led.off()
    print(f"\n⚠️  Fout opgetreden: {e}")
    sys.exit(1)
