#!/usr/bin/env python3
"""Testet einen SG90 per Pfeiltasten mit Hardware-PWM (Raspberry Pi 5, GPIO18).

Die Pulse kommen vom PWM-Baustein im RP1-Chip, nicht vom CPU-Timing.
Die fruehere Version mit Software-PWM (gpiozero/lgpio) liess den Servo
staendig zucken.

Voraussetzung: Overlay pi5-pwm-gpio18 ist geladen (siehe README,
"Hardware PWM on GPIO18"). Dann gibt es unter /sys/class/pwm einen Chip,
dessen Geraetepfad "98000" enthaelt (RP1 PWM0). GPIO18 = Kanal 2.

Verkabelung (SG90 -> Raspberry Pi 5):
    Orange (Signal) -> Pin 12 (GPIO18)
    Braun  (GND)    -> Pin 14 (GND), gemeinsame Masse mit der Servo-Versorgung
    Rot    (5 V)    -> externe 5-V-Quelle (Powerbank), nie an den 5-V-Pin des Pi

Start (sysfs-Schreibzugriffe brauchen root):
Erst einen gültigen PWM Zyklus starten
    sudo sh -c 'echo 20000000 > /sys/class/pwm/pwmchip0/pwm2/period'

Dann das script:
    sudo python3 servo_test.py

Bedienung: Pfeil hoch/runter = Winkel aendern, q = beenden.
"""

import curses
import os
import sys
import time

PWM_CLASS_DIR = "/sys/class/pwm"
RP1_PWM0_ADDR = "98000"
CHANNEL = 2

PERIOD_NS = 20_000_000  # 20 ms = 50 Hz
STEP_DEG = 10
MIN_ANGLE = 0
MAX_ANGLE = 180

# SG90: ca. 0,5 ms (0 Grad) bis 2,4 ms (180 Grad)
MIN_PULSE_NS = 500_000
MAX_PULSE_NS = 2_400_000


def find_rp1_pwm0_chip():
    """Sucht den pwmchip von RP1 PWM0; die Nummer kann sich je Boot aendern."""
    for name in sorted(os.listdir(PWM_CLASS_DIR)):
        path = os.path.join(PWM_CLASS_DIR, name)
        if RP1_PWM0_ADDR in os.path.realpath(path):
            return path
    return None


def write(path, value):
    with open(path, "w") as f:
        f.write(str(value))


def angle_to_pulse_ns(angle):
    # Pulsbreite linear zwischen MIN_PULSE_NS und MAX_PULSE_NS
    frac = (angle - MIN_ANGLE) / (MAX_ANGLE - MIN_ANGLE)
    return int(MIN_PULSE_NS + frac * (MAX_PULSE_NS - MIN_PULSE_NS))


def setup_channel(chip):
    channel_dir = os.path.join(chip, f"pwm{CHANNEL}")
    if not os.path.isdir(channel_dir):
        write(os.path.join(chip, "export"), CHANNEL)
        # sysfs legt den Kanalordner asynchron an
        for _ in range(50):
            if os.path.isdir(channel_dir):
                break
            time.sleep(0.02)
    # Erst eine gueltige Periode setzen; ein frisch exportierter Kanal hat period=0.
    write(os.path.join(channel_dir, "period"), PERIOD_NS)
    write(os.path.join(channel_dir, "duty_cycle"), 0)
    return channel_dir


def run(stdscr, channel_dir):
    duty_path = os.path.join(channel_dir, "duty_cycle")
    angle = 91 # ist in der aktuellen Position des Wellenhebels und des Lidar decks die horizontale Ausrichtung des Lidars
    write(duty_path, angle_to_pulse_ns(angle))
    write(os.path.join(channel_dir, "enable"), 1)

    stdscr.addstr(0, 0, "Hardware-PWM | Pfeil hoch/runter: Winkel aendern, q: beenden")
    while True:
        pulse_ns = angle_to_pulse_ns(angle)
        stdscr.addstr(2, 0, f"Winkel: {angle:3d} deg   Puls: {pulse_ns / 1e6:.2f} ms   ")
        stdscr.addstr(3, 0, f"Kanal:  {channel_dir}")
        stdscr.refresh()

        key = stdscr.getch()
        if key == curses.KEY_UP:
            angle = min(angle + STEP_DEG, MAX_ANGLE)
        elif key == curses.KEY_DOWN:
            angle = max(angle - STEP_DEG, MIN_ANGLE)
        elif key in (ord("q"), ord("Q")):
            break
        write(duty_path, angle_to_pulse_ns(angle))


def main():
    chip = find_rp1_pwm0_chip()
    if chip is None:
        sys.exit(f"Kein PWM-Chip mit '{RP1_PWM0_ADDR}' unter {PWM_CLASS_DIR} gefunden. "
                 "Ist das Overlay pi5-pwm-gpio18 geladen? (ls -l /sys/class/pwm/)")
    try:
        channel_dir = setup_channel(chip)
    except PermissionError:
        sys.exit("Keine Schreibrechte auf sysfs -> mit sudo starten.")

    try:
        curses.wrapper(run, channel_dir)
    finally:
        # Signal abschalten, damit der Servo nicht weiter angesteuert wird
        write(os.path.join(channel_dir, "enable"), 0)


if __name__ == "__main__":
    main()
