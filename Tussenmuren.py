# Renz Henderieckx - Eindwerk
# Tussenmuren: alleen de code voor het rijden en sturen tussen 2 muren zonder bochten

from gpiozero import DistanceSensor, Motor
from time import sleep

# Ultrasone sensoren
sensor_links = DistanceSensor(echo=24, trigger=23, max_distance=2)
sensor_rechts = DistanceSensor(echo=27, trigger=17, max_distance=2)
sensor_voor = DistanceSensor(echo=13, trigger=12, max_distance=2)

# Motoren
motor_links = Motor(forward=21, backward=20)
motor_rechts = Motor(forward=6, backward=5)

# ===== INITIALISATIE (BELANGRIJK!) =====
afstand_links = sensor_links.distance * 100
afstand_rechts = sensor_rechts.distance * 100

try:
    while True:
        # GESMEERDE SENSORWAARDEN (ruis eruit → stabieler sturen)
        afstand_links = afstand_links * 0.7 + sensor_links.distance * 100 * 0.3
        afstand_rechts = afstand_rechts * 0.7 + sensor_rechts.distance * 100 * 0.3
        afstand_voor = sensor_voor.distance * 100

        print(f"Links: {afstand_links:.1f} | Rechts: {afstand_rechts:.1f} | Voor: {afstand_voor:.1f}")

        basis = 0.8  # snelheid voor recht en stabiel rijden

        # ---- Links/rechts correctie ----
        # Verschil berekenen tussen de afstanden
        verschil_l = afstand_links - afstand_rechts
        verschil_r = afstand_rechts - afstand_links

        #links verder weg → dus RECHTS bijsturen
        if verschil_r > verschil_l:
            corigatie = basis - (abs(verschil_r) / 40)
            corigatie = max(0.2, min(corigatie, 1))
            motor_rechts.forward(corigatie)  # rechts trager
            motor_links.forward(basis)       # links sneller
        #rechts verder weg → dus LINKS bijsturen
        elif verschil_l > verschil_r:
            corigatie = basis - (abs(verschil_l) / 40)
            corigatie = max(0.2, min(corigatie, 1))
            motor_rechts.forward(basis)      # rechts sneller
            motor_links.forward(corigatie)   # links trager
        # Beide gelijk → recht rijden
        else:
            motor_links.forward(basis)
            motor_rechts.forward(basis)

        sleep(0.02)

except KeyboardInterrupt:
    motor_links.stop()
    motor_rechts.stop()
    print("Gestopt.")
