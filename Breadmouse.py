# Renz Henderieckx - Eindwerk
# Alle componenten in 1 code voor op het breadbord

import spidev
import time
import os
from gpiozero import LED, Motor, DistanceSensor

# ==================================================
# SPI setup MCP3008 (LiPo meting)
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

# Spanningsdeler
Vref = 3.3
R1 = 33000
R2 = 10000

def read_lipo_voltage():
    adc_value = read_adc(channel)
    Vout = (adc_value / 1023.0) * Vref
    Vin = Vout * (R1 + R2) / R2
    return Vin

# ==================================================
# RGB LEDs
# ==================================================
led_rood = LED(14)
led_groen = LED(18)
led_blauw = LED(15)


# ==================================================
# Motoren
# ==================================================
motor_links = Motor(forward=21, backward=20)
motor_rechts = Motor(forward=6, backward=5)

# ==================================================
# Ultrasone sensoren
# ==================================================
sensor_links = DistanceSensor(echo=24, trigger=23, max_distance=2)
sensor_rechts = DistanceSensor(echo=27, trigger=17, max_distance=2)
sensor_voor = DistanceSensor(echo=13, trigger=12, max_distance=2)

print("🚀 Robot gestart – alles actief (zonder shutdown knop)")

# ==================================================
# MAIN LOOP
# ==================================================
try:
    while True:

        # ---------- LiPo ----------
        voltage = read_lipo_voltage()

        if voltage > 12.0:
            led_blauw.on()
        elif voltage < 10.5:
            led_rood.on()
        else:
            led_groen.on()

        # ---------- Ultrasoon ----------
        afstand_links = sensor_links.distance * 100
        afstand_voor = sensor_voor.distance * 100
        afstand_rechts = sensor_rechts.distance * 100

        # ---------- Motoren ----------
        motor_links.forward(0.6)
        motor_rechts.forward(0.6)

        # ---------- Debug ----------
        print(
            f"🔋 {voltage:.2f} V | "
            f"L: {afstand_links:.1f} cm | "
            f"V: {afstand_voor:.1f} cm | "
            f"R: {afstand_rechts:.1f} cm"
        )

        time.sleep(1)

except KeyboardInterrupt:
    print("\n🛑 Handmatig gestopt")

finally:
    motor_links.stop()
    motor_rechts.stop()
    spi.close()
