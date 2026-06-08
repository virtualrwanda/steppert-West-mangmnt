#!/usr/bin/env python3
"""
SMART BIN + SORTER + MODERN GUI (CustomTkinter)
- Your servo logic: 100% unchanged
- Real-time bin %, proximity, hazard
- **ALL sensor values displayed**
- Beautiful, responsive GUI
- Non-blocking, multi-threaded
"""
import RPi.GPIO as GPIO
import time
import signal
import sys
import threading
import statistics
from datetime import datetime
from collections import deque
import customtkinter as ctk
from PIL import Image, ImageTk
import subprocess
import time
# ==============================
# === CONFIGURATION ===
# ==============================

# Command to capture an image
command = ["libcamera-still", "-o", "image.jpg", "-t", "2000"]


PINS = {
    'HAZARDOUS_DIGITAL_PIN': 27,
    'BIN_TRIG': 6,
    'BIN_ECHO': 13,
    'PROXIMITY_TRIG': 23,
    'PROXIMITY_ECHO': 24,
}
BIN_EMPTY_HEIGHT_CM = 58.98
BIN_FULL_HEIGHT_CM   = 8.0
TEMPERATURE_C = 22.5
SAMPLES_PER_READ = 3
PROXIMITY_THRESHOLD_CM = 30
HAZARD_ACTIVE_LOW = True

# Sorting pins
SERVO1_PIN = 12
SERVO2_PIN = 5
METAL_SENSOR_PIN = 17
IR_OBSTACLE_PIN = 25
PIR_PIN = 21
LED_PIN = 18

# Servo angles
CENTER_ANGLE = 123
SERVO1_MAX = 198
SERVO1_MIN = 2
SERVO2_CENTER = 123
SERVO2_MAX = 180
SERVO2_MIN = 0

GUI_UPDATE_MS = 200

# Thread-safe data
sensor_data = {
    'bin_dist': None,
    'fill_pct': 0,
    'prox_dist': None,
    'hazard': False,
    'Waste': False,
    'metal': False,
    'ir_obstacle': False,
    'status': "Ready",
    'timestamp': None
}
data_lock = threading.Lock()
servo1 = None
servo2 = None
previous_Waste = False

# ==============================
# === SERVO CONTROL (UNCHANGED) ===
# ==============================
def set_servo_angle(servo, angle):
    angle = max(0, min(180, angle))
    duty = 2 + (angle / 18)
    servo.ChangeDutyCycle(duty)
    time.sleep(0.5)
    servo.ChangeDutyCycle(0)

# ==============================
# === ULTRASONIC SENSOR THREAD ===
# ==============================
def ultrasonic_thread():
    def measure_distance(trig, echo, temp=TEMPERATURE_C, timeout=0.5):
        speed = 343.0 * (1 + (temp - 20.0) / 500.0)
        GPIO.output(trig, True)
        time.sleep(0.00001)
        GPIO.output(trig, False)
        start = time.time()
        pulse_start = pulse_end = None
        while GPIO.input(echo) == 0 and time.time() - start < timeout:
            pulse_start = time.time()
        while GPIO.input(echo) == 1 and time.time() - start < timeout:
            pulse_end = time.time()
        if not (pulse_start and pulse_end): return None
        duration = pulse_end - pulse_start
        dist = (duration * speed * 100) / 2
        return round(dist, 2) if 2 <= dist <= 400 else None

    bin_readings = deque(maxlen=SAMPLES_PER_READ)
    prox_readings = deque(maxlen=SAMPLES_PER_READ)

    while True:
        d = measure_distance(PINS['BIN_TRIG'], PINS['BIN_ECHO'])
        if d: bin_readings.append(d)
        d = measure_distance(PINS['PROXIMITY_TRIG'], PINS['PROXIMITY_ECHO'])
        if d: prox_readings.append(d)

        with data_lock:
            bin_dist = statistics.median(bin_readings) if bin_readings else None
            prox_dist = statistics.median(prox_readings) if prox_readings else None

            fill = 0
            if bin_dist:
                if bin_dist <= BIN_FULL_HEIGHT_CM:
                    fill = 100
                elif bin_dist < BIN_EMPTY_HEIGHT_CM:
                    fill_height = BIN_EMPTY_HEIGHT_CM - bin_dist
                    total = BIN_EMPTY_HEIGHT_CM - BIN_FULL_HEIGHT_CM
                    fill = round((fill_height / total) * 100, 1)

            hazard = GPIO.input(PINS['HAZARDOUS_DIGITAL_PIN']) == (0 if HAZARD_ACTIVE_LOW else 1)
            Waste = GPIO.input(PIR_PIN)
            metal = GPIO.input(METAL_SENSOR_PIN) == 0
            ir_obstacle = GPIO.input(IR_OBSTACLE_PIN) == 0   # 0 = obstacle detected

            sensor_data.update({
                'bin_dist': bin_dist,
                'fill_pct': fill,
                'prox_dist': prox_dist,
                'hazard': hazard,
                'Waste': Waste,
                'metal': metal,
                'ir_obstacle': ir_obstacle,
                'timestamp': datetime.now()
            })
        time.sleep(0.05)

# ==============================
# === GUI CLASS (ALL SENSORS SHOWN) ===
# ==============================
class SmartBinApp(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("Smart Bin System")
        self.geometry("860x540")                # a bit larger to fit extra widgets
        ctk.set_appearance_mode("dark")
        ctk.set_default_color_theme("blue")

        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(0, weight=1)

        self.main_frame = ctk.CTkFrame(self, corner_radius=15)
        self.main_frame.grid(row=0, column=0, padx=20, pady=20, sticky="nsew")
        self.main_frame.grid_columnconfigure((0,1), weight=1)

        # ---------- TITLE ----------
        title = ctk.CTkLabel(self.main_frame,
                             text="SMART BIN MONITOR",
                             font=ctk.CTkFont(size=24, weight="bold"))
        title.grid(row=0, column=0, columnspan=2, pady=(10, 15))

        # ---------- LEFT COLUMN ----------
        # Bin level
        self.bin_frame = ctk.CTkFrame(self.main_frame)
        self.bin_frame.grid(row=1, column=0, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(self.bin_frame, text="Bin Fullness", font=ctk.CTkFont(size=16)).pack(pady=5)
        self.bin_progress = ctk.CTkProgressBar(self.bin_frame, width=200)
        self.bin_progress.pack(pady=8)
        self.bin_progress.set(0)
        self.bin_label = ctk.CTkLabel(self.bin_frame, text="--- cm (0%)", font=ctk.CTkFont(size=14))
        self.bin_label.pack()

        # Hazard
        self.hazard_frame = ctk.CTkFrame(self.main_frame)
        self.hazard_frame.grid(row=2, column=0, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(self.hazard_frame, text="Hazard Sensor", font=ctk.CTkFont(size=16)).pack(pady=5)
        self.hazard_label = ctk.CTkLabel(self.hazard_frame, text="Inactive", font=ctk.CTkFont(size=14))
        self.hazard_label.pack()

        # ---------- RIGHT COLUMN ----------
        # Proximity
        self.prox_frame = ctk.CTkFrame(self.main_frame)
        self.prox_frame.grid(row=1, column=1, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(self.prox_frame, text="Proximity", font=ctk.CTkFont(size=16)).pack(pady=5)
        self.prox_label = ctk.CTkLabel(self.prox_frame, text="--- cm", font=ctk.CTkFont(size=14))
        self.prox_label.pack(pady=10)

        # PIR (Waste detection)
        self.pir_frame = ctk.CTkFrame(self.main_frame)
        self.pir_frame.grid(row=2, column=1, padx=10, pady=8, sticky="nsew")
        ctk.CTkLabel(self.pir_frame, text="Waste (PIR)", font=ctk.CTkFont(size=16)).pack(pady=5)
        self.pir_label = ctk.CTkLabel(self.pir_frame, text="No", font=ctk.CTkFont(size=14))
        self.pir_label.pack()

        # ---------- BOTTOM ROW (extra sensors) ----------
        # Metal & IR obstacle
        self.extra_frame = ctk.CTkFrame(self.main_frame)
        self.extra_frame.grid(row=3, column=0, columnspan=2, padx=10, pady=8, sticky="nsew")
        self.extra_frame.grid_columnconfigure((0,1), weight=1)

        self.metal_label = ctk.CTkLabel(self.extra_frame, text="Metal: No", font=ctk.CTkFont(size=14))
        self.metal_label.grid(row=0, column=0, padx=15, pady=5, sticky="w")

        self.ir_label = ctk.CTkLabel(self.extra_frame, text="IR Obstacle: No", font=ctk.CTkFont(size=14))
        self.ir_label.grid(row=0, column=1, padx=15, pady=5, sticky="e")

        # ---------- STATUS ----------
        self.status_frame = ctk.CTkFrame(self.main_frame)
        self.status_frame.grid(row=4, column=0, columnspan=2, padx=10, pady=8, sticky="nsew")
        self.status_label = ctk.CTkLabel(self.status_frame,
                                         text="Status: Ready",
                                         font=ctk.CTkFont(size=16))
        self.status_label.pack(pady=10)

        # ---------- LOG ----------
        self.log_text = ctk.CTkTextbox(self.main_frame, height=110)
        self.log_text.grid(row=5, column=0, columnspan=2, padx=10, pady=10, sticky="nsew")
        self.log("System initialized.")

        # Start periodic GUI refresh
        self.update_gui()

    # ------------------------------------------------------------------
    def log(self, msg):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_text.insert("end", f"[{ts}] {msg}\n")
        self.log_text.see("end")

    # ------------------------------------------------------------------
    def update_gui(self):
        with data_lock:
            d = sensor_data.copy()

        # ---- Bin ----
        if d['bin_dist'] is not None:
            self.bin_label.configure(text=f"{d['bin_dist']:.1f} cm ({d['fill_pct']}%)")
            self.bin_progress.set(d['fill_pct'] / 100)
        else:
            self.bin_label.configure(text="ERR cm (0%)")
            self.bin_progress.set(0)

        # ---- Proximity ----
        if d['prox_dist'] is not None:
            alert = "  !! " if d['prox_dist'] < PROXIMITY_THRESHOLD_CM else ""
            self.prox_label.configure(text=f"{d['prox_dist']:.1f} cm{alert}")
        else:
            self.prox_label.configure(text="ERR cm")

        # ---- Hazard ----
        self.hazard_label.configure(
            text="ACTIVE" if d['hazard'] else "Inactive",
            text_color="red" if d['hazard'] else "lightgray"
        )

        # ---- PIR (Waste) ----
        self.pir_label.configure(
            text="YES" if d['Waste'] else "No",
            text_color="orange" if d['Waste'] else "lightgray"
        )

        # ---- Metal ----
        self.metal_label.configure(
            text="Metal: YES" if d['metal'] else "Metal: No",
            text_color="gold" if d['metal'] else "lightgray"
        )

        # ---- IR Obstacle ----
        self.ir_label.configure(
            text="IR Obstacle: YES" if d['ir_obstacle'] else "IR Obstacle: No",
            text_color="cyan" if d['ir_obstacle'] else "lightgray"
        )

        # ---- Status line ----
        if d['hazard']:
            self.status_label.configure(text="HAZARD DETECTED!", text_color="red")
        elif d['Waste']:
            self.status_label.configure(text="Sorting in progress...", text_color="orange")
        else:
            self.status_label.configure(text="Status: Ready", text_color="lightgreen")

        self.after(GUI_UPDATE_MS, self.update_gui)

# ==============================
# === GPIO SETUP ===
# ==============================
def setup():
    global servo1, servo2
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BCM)

    # Sorting
    GPIO.setup(LED_PIN, GPIO.OUT)
    GPIO.output(LED_PIN, GPIO.LOW)
    GPIO.setup(PIR_PIN, GPIO.IN)
    GPIO.setup(METAL_SENSOR_PIN, GPIO.IN)
    GPIO.setup(IR_OBSTACLE_PIN, GPIO.IN)
    GPIO.setup(SERVO1_PIN, GPIO.OUT)
    GPIO.setup(SERVO2_PIN, GPIO.OUT)

    servo1 = GPIO.PWM(SERVO1_PIN, 50)
    servo2 = GPIO.PWM(SERVO2_PIN, 50)
    servo1.start(0)
    servo2.start(0)
    set_servo_angle(servo1, CENTER_ANGLE)
    set_servo_angle(servo2, SERVO2_CENTER)

    # Dustbin
    for trig, echo in [(PINS['BIN_TRIG'], PINS['BIN_ECHO']),
                       (PINS['PROXIMITY_TRIG'], PINS['PROXIMITY_ECHO'])]:
        GPIO.setup(trig, GPIO.OUT)
        GPIO.setup(echo, GPIO.IN)
        GPIO.output(trig, False)

    GPIO.setup(PINS['HAZARDOUS_DIGITAL_PIN'], GPIO.IN,
               pull_up_down=GPIO.PUD_UP if HAZARD_ACTIVE_LOW else GPIO.PUD_DOWN)

    print("Calibrating PIR... (5s)")
    time.sleep(5)

# ==============================
# === CLEAN EXIT ===
# ==============================
def signal_handler(sig, frame):
    print("\nShutting down...")
    try:
        set_servo_angle(servo1, CENTER_ANGLE)
        set_servo_angle(servo2, SERVO2_CENTER)
        servo1.stop()
        servo2.stop()
    except: pass
    GPIO.cleanup()
    sys.exit(0)

signal.signal(signal.SIGINT, signal_handler)

# ==============================
# === MAIN ===
# ==============================
if __name__ == "__main__":
    setup()

    # Sensor thread
    threading.Thread(target=ultrasonic_thread, daemon=True).start()

    # GUI
    app = SmartBinApp()

    # === ORIGINAL SORTING LOOP (unchanged) ===
    def sorting_loop():
        global previous_Waste
        try:
            while True:
                Waste = GPIO.input(PIR_PIN)
                if Waste and not previous_Waste:
                    subprocess.run(command, check=True)
                    print("✅ Image saved as image.jpg")
                    app.log("Waste Detected!")
                    GPIO.output(LED_PIN, GPIO.HIGH)
                    metal_detected = GPIO.input(METAL_SENSOR_PIN)
                    if metal_detected == 0:
                        app.log("METAL DETECTED!")
                        set_servo_angle(servo1, SERVO2_MAX)
                        time.sleep(0.5)
                        set_servo_angle(servo1, -80)
                    else:
                        app.log("NO METAL")
                        set_servo_angle(servo2, SERVO1_MIN)
                        set_servo_angle(servo2, SERVO1_MAX)
                        time.sleep(0.6)
                        set_servo_angle(servo1, SERVO2_MIN)
                        time.sleep(0.6)
                        set_servo_angle(servo2, SERVO2_CENTER)
                    previous_Waste = True
                elif not Waste and previous_Waste:
                    app.log("No Waste")
                    GPIO.output(LED_PIN, GPIO.LOW)
                    set_servo_angle(servo1, CENTER_ANGLE)
                    set_servo_angle(servo2, SERVO2_CENTER)
                    previous_Waste = False
                time.sleep(0.1)
        except Exception as e:
            app.log(f"Error: {e}")

    threading.Thread(target=sorting_loop, daemon=True).start()

    app.mainloop()
    signal_handler(None, None)