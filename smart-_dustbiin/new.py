#!/usr/bin/env python3
import RPi.GPIO as GPIO
import time

IR_OBSTACLE_PIN = 25

GPIO.setmode(GPIO.BCM)
GPIO.setup(IR_OBSTACLE_PIN, GPIO.IN)

def obstacle_detected(channel):
    if GPIO.input(IR_OBSTACLE_PIN) == 0:
        print("🚫 Obstacle detected!")
    else:
        print("✅ Obstacle cleared!")

# Detect both rising and falling edges
GPIO.add_event_detect(IR_OBSTACLE_PIN, GPIO.BOTH, callback=obstacle_detected, bouncetime=150)

print("Monitoring IR obstacle sensor on GPIO 26 (Press CTRL+C to exit)\n")

try:
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print("\nExiting...")
finally:
    GPIO.cleanup()
