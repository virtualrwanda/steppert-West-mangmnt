#!/usr/bin/env python3
"""
Smart Waste Management System – Modern GUI & Robust Data Sync
Hardware: Raspberry Pi + Sensors + Camera + Arduino
"""

import os
import sys
import json
import sqlite3
import threading
import time
import queue
import shutil
import subprocess
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Optional, Dict, Any

import customtkinter as ctk
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from PIL import Image, ImageDraw, ImageFont
from ultralytics import YOLO
import requests

# ================================
# 1. CONFIGURATION (load from file)
# ================================
CONFIG_FILE = "config.json"

DEFAULT_CONFIG = {
    "api": {
        "base_url": "https://smartbin.mgrfcompany.rw/insert_data.php",
        "timeout": 10,
        "retry_attempts": 3
    },
    "gpio": {
        "ir_obstacle_pin": 25,
        "buzzer_pin": 16,
        "led_pin": 18,
        "gas_sensor_pin": 27,
        "metal_sensor_pin": 17,
        "bin_trig_a": 6,
        "bin_echo_a": 13,
        "proximity_trig_b": 23,
        "proximity_echo_b": 24
    },
    "bin_dimensions": {
        "bin_a_empty_cm": 58.98,
        "bin_a_full_cm": 8.0,
        "bin_b_empty_cm": 38.98,
        "bin_b_full_cm": 8.0
    },
    "system": {
        "model_path": "best.pt",
        "video_file": "video.h264",
        "frame_dir": "processed_frames",
        "baud_rate": 9600,
        "record_duration_ms": 4000,
        "temp_frame_rate": 2,
        "classification_confidence": 0.5
    },
    "class_mapping": {
        "metal": "METAL",
        "can": "METAL",
        "iron": "METAL",
        "plastic": "PLASTICS",
        "bottle": "PLASTICS",
        "trash": "IMYANDA",
        "waste": "IMYANDA"
    }
}

def load_config():
    if Path(CONFIG_FILE).exists():
        with open(CONFIG_FILE) as f:
            user_config = json.load(f)
        # merge with defaults (simple recursive merge could be done, but here we just update top-level keys)
        config = DEFAULT_CONFIG.copy()
        for k, v in user_config.items():
            if k in config and isinstance(config[k], dict) and isinstance(v, dict):
                config[k].update(v)
            else:
                config[k] = v
        return config
    else:
        # save default config for user
        with open(CONFIG_FILE, 'w') as f:
            json.dump(DEFAULT_CONFIG, f, indent=4)
        return DEFAULT_CONFIG

CONFIG = load_config()

# ================================
# 2. OFFLINE STORAGE (SQLite)
# ================================
DB_FILE = "offline_queue.db"

def init_db():
    conn = sqlite3.connect(DB_FILE)
    c = conn.cursor()
    c.execute('''CREATE TABLE IF NOT EXISTS upload_queue
                 (id INTEGER PRIMARY KEY AUTOINCREMENT,
                  payload TEXT,
                  timestamp DATETIME DEFAULT CURRENT_TIMESTAMP,
                  attempts INTEGER DEFAULT 0)''')
    conn.commit()
    conn.close()

def queue_payload(payload: dict):
    conn = sqlite3.connect(DB_FILE)
    c = conn.cursor()
    c.execute("INSERT INTO upload_queue (payload) VALUES (?)", (json.dumps(payload),))
    conn.commit()
    conn.close()

def get_queued_payloads(limit=10):
    conn = sqlite3.connect(DB_FILE)
    c = conn.cursor()
    c.execute("SELECT id, payload FROM upload_queue ORDER BY timestamp LIMIT ?", (limit,))
    rows = c.fetchall()
    conn.close()
    return rows

def delete_queued_payload(payload_id):
    conn = sqlite3.connect(DB_FILE)
    c = conn.cursor()
    c.execute("DELETE FROM upload_queue WHERE id = ?", (payload_id,))
    conn.commit()
    conn.close()

def increment_attempt(payload_id):
    conn = sqlite3.connect(DB_FILE)
    c = conn.cursor()
    c.execute("UPDATE upload_queue SET attempts = attempts + 1 WHERE id = ?", (payload_id,))
    conn.commit()
    conn.close()

# ================================
# 3. CLOUD SYNC WORKER (Background)
# ================================
class CloudSyncWorker:
    def __init__(self, api_config):
        self.api_config = api_config
        self.queue = queue.Queue()
        self.running = True
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()

    def _worker(self):
        while self.running:
            try:
                # First, process any pending offline items
                pending = get_queued_payloads()
                for pid, payload_str in pending:
                    payload = json.loads(payload_str)
                    if self._upload(payload):
                        delete_queued_payload(pid)
                    else:
                        increment_attempt(pid)
                        # Optionally, if attempts > max, drop or mark as failed
                    time.sleep(1)  # small delay between retries

                # Then process new items from the queue
                try:
                    payload = self.queue.get(timeout=5)
                except queue.Empty:
                    continue

                if not self._upload(payload):
                    # If upload fails, store offline
                    queue_payload(payload)
            except Exception as e:
                print(f"Cloud sync worker error: {e}")

    def _upload(self, payload):
        try:
            headers = {'Content-Type': 'application/json'}
            resp = requests.post(
                self.api_config['base_url'],
                data=json.dumps(payload),
                headers=headers,
                timeout=self.api_config['timeout']
            )
            if resp.status_code == 200:
                print(f"✅ Uploaded: {payload.get('waste_category')}")
                return True
            else:
                print(f"⚠️ Upload failed: {resp.status_code}")
                return False
        except Exception as e:
            print(f"❌ Upload exception: {e}")
            return False

    def add(self, payload):
        self.queue.put(payload)

    def stop(self):
        self.running = False

# ================================
# 4. HARDWARE MANAGER (unchanged logic, but uses CONFIG)
# ================================
class HardwareManager:
    def __init__(self):
        self.gpio_available = False
        self.running = True
        self.data = {
            "metal": False, "gas": False, "ir": False,
            "dist_a": 0.0, "dist_b": 0.0
        }

        try:
            import RPi.GPIO as GPIO
            self.GPIO = GPIO
            self.GPIO.setmode(self.GPIO.BCM)
            self.GPIO.setwarnings(False)

            # Inputs
            self.GPIO.setup(CONFIG['gpio']['ir_obstacle_pin'], self.GPIO.IN, pull_up_down=self.GPIO.PUD_DOWN)
            self.GPIO.setup(CONFIG['gpio']['metal_sensor_pin'], self.GPIO.IN, pull_up_down=self.GPIO.PUD_DOWN)
            self.GPIO.setup(CONFIG['gpio']['gas_sensor_pin'], self.GPIO.IN, pull_up_down=self.GPIO.PUD_DOWN)
            self.GPIO.setup(CONFIG['gpio']['bin_echo_a'], self.GPIO.IN)
            self.GPIO.setup(CONFIG['gpio']['proximity_echo_b'], self.GPIO.IN)

            # Outputs
            self.GPIO.setup(CONFIG['gpio']['bin_trig_a'], self.GPIO.OUT)
            self.GPIO.setup(CONFIG['gpio']['proximity_trig_b'], self.GPIO.OUT)
            self.GPIO.setup(CONFIG['gpio']['buzzer_pin'], self.GPIO.OUT)
            self.GPIO.setup(CONFIG['gpio']['led_pin'], self.GPIO.OUT)

            self.GPIO.output(CONFIG['gpio']['bin_trig_a'], False)
            self.GPIO.output(CONFIG['gpio']['proximity_trig_b'], False)

            self.gpio_available = True
            print("✅ Hardware Initialized")
            self.thread = threading.Thread(target=self._sensor_loop, daemon=True)
            self.thread.start()
        except Exception as e:
            print(f"❌ GPIO Error: {e}")

    def _measure_distance(self, trig, echo):
        if not self.gpio_available:
            return 0.0
        self.GPIO.output(trig, True)
        time.sleep(0.00001)
        self.GPIO.output(trig, False)

        start = time.time()
        stop = time.time()
        timeout = time.time() + 0.1  # increased timeout

        while self.GPIO.input(echo) == 0:
            start = time.time()
            if start > timeout:
                return 0.0
        while self.GPIO.input(echo) == 1:
            stop = time.time()
            if stop > timeout:
                return 0.0

        elapsed = stop - start
        return (elapsed * 34300) / 2

    def _sensor_loop(self):
        while self.running and self.gpio_available:
            try:
                self.data["metal"] = (self.GPIO.input(CONFIG['gpio']['metal_sensor_pin']) == 0)
                self.data["ir"] = (self.GPIO.input(CONFIG['gpio']['ir_obstacle_pin']) == 1)
                self.data["gas"] = (self.GPIO.input(CONFIG['gpio']['gas_sensor_pin']) == 0)

                self.data["dist_a"] = self._measure_distance(CONFIG['gpio']['bin_trig_a'], CONFIG['gpio']['bin_echo_a'])
                time.sleep(0.05)
                self.data["dist_b"] = self._measure_distance(CONFIG['gpio']['proximity_trig_b'], CONFIG['gpio']['proximity_echo_b'])

                time.sleep(0.1)
            except Exception as e:
                print(f"Sensor loop error: {e}")

    def get_latest(self):
        return self.data

    def get_bin_percentages(self):
        d = self.data
        dims = CONFIG['bin_dimensions']
        fill_a = 0
        if d['dist_a'] > 0:
            fill_a = (dims['bin_a_empty_cm'] - d['dist_a']) / (dims['bin_a_empty_cm'] - dims['bin_a_full_cm']) * 100
            fill_a = max(0, min(100, fill_a))

        fill_b = 0
        if d['dist_b'] > 0:
            fill_b = (dims['bin_b_empty_cm'] - d['dist_b']) / (dims['bin_b_empty_cm'] - dims['bin_b_full_cm']) * 100
            fill_b = max(0, min(100, fill_b))

        return round(fill_a, 2), round(fill_b, 2)

    def cleanup(self):
        self.running = False
        if self.gpio_available:
            self.GPIO.cleanup()

# ================================
# 5. SERIAL & UTILS
# ================================
def send_serial(command):
    try:
        import serial
        for port in ["/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0"]:
            if os.path.exists(port):
                with serial.Serial(port, CONFIG['system']['baud_rate'], timeout=2) as ser:
                    time.sleep(2)
                    msg = f"CLASS:{command}\n"
                    ser.write(msg.encode('utf-8'))
                    return True
    except Exception as e:
        print(f"Serial error: {e}")
    return False

def draw_overlay(img, text, conf):
    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)
    except:
        font = ImageFont.load_default()

    label = f"{text} {conf:.1%}"
    bbox = draw.textbbox((0, 0), label, font=font)
    w = bbox[2] - bbox[0] + 20
    h = bbox[3] - bbox[1] + 20

    draw.rectangle([10, 10, 10 + w, 10 + h], fill="#00ff00", outline="black", width=2)
    draw.text((20, 20), label, font=font, fill="black")
    return img

# ================================
# 6. PIPELINE LOGIC (with callbacks)
# ================================
def process_pipeline(model, hw, callbacks, cloud_worker):
    """
    callbacks: dict with keys: on_status, on_result, on_plot, on_log
    """
    video_path = Path(CONFIG['system']['video_file'])
    temp_dir = Path("temp_frames")

    # 1. Notify start
    callbacks['on_log']("Pipeline started (IR triggered)")

    # 2. Delete old video
    if video_path.exists():
        try:
            video_path.unlink()
        except Exception as e:
            callbacks['on_log'](f"Error deleting old video: {e}")

    # 3. Record video
    try:
        cmd = [
            "libcamera-vid",
            "-t", str(CONFIG['system']['record_duration_ms']),
            "--nopreview",
            "-o", str(video_path)
        ]
        subprocess.run(cmd, check=True, capture_output=True)
        if not video_path.exists() or video_path.stat().st_size == 0:
            callbacks['on_log']("Recording failed: empty video")
            callbacks['on_status']("Recording failed")
            return
        callbacks['on_log']("Video recorded")
    except Exception as e:
        callbacks['on_log'](f"Recording error: {e}")
        callbacks['on_status']("Camera error")
        return

    # 4. Extract frames
    temp_dir.mkdir(parents=True, exist_ok=True)
    try:
        subprocess.run([
            "ffmpeg", "-i", str(video_path),
            "-vf", f"fps={CONFIG['system']['temp_frame_rate']}",
            str(temp_dir / "f_%03d.jpg")
        ], check=True, capture_output=True)
        callbacks['on_log']("Frames extracted")
    except Exception as e:
        callbacks['on_log'](f"Frame extraction error: {e}")
        callbacks['on_status']("FFmpeg error")
        shutil.rmtree(temp_dir, ignore_errors=True)
        return

    frames = sorted(temp_dir.glob("*.jpg"))
    if not frames:
        callbacks['on_log']("No frames extracted")
        callbacks['on_status']("No frames")
        shutil.rmtree(temp_dir)
        return

    best_conf = 0.0
    best_class = "Unknown"
    best_img_display = None
    original_class = "Unknown"
    metal_detected_by_sensor = hw.get_latest()["metal"]

    # Process frames
    for fp in frames:
        img = Image.open(fp)
        results = model.predict(img, conf=CONFIG['system']['classification_confidence'], verbose=False)[0]

        c_name = None
        c_conf = 0.0
        if hasattr(results, 'probs') and results.probs:
            c_name = results.names[results.probs.top1]
            c_conf = results.probs.top1conf.item()
        elif len(results.boxes) > 0:
            c_name = results.names[int(results.boxes.cls[0])]
            c_conf = results.boxes.conf[0].item()

        if c_name and c_conf > best_conf:
            best_conf = c_conf
            original_class = c_name
            best_img_display = draw_overlay(img.copy(), c_name, c_conf)

    # Metal sensor override
    if metal_detected_by_sensor:
        callbacks['on_log']("Metal sensor triggered – overriding to METAL")
        final_cmd = "METAL"
        display_text = "Metal (Sensor)"
        is_metal_confirmed = True
        # Add overlay if we have an image
        if best_img_display:
            draw = ImageDraw.Draw(best_img_display)
            draw.rectangle([10, 60, 400, 110], fill="blue")
            draw.text((20, 70), "METAL SENSOR OVERRIDE", fill="white")
            draw.text((20, 90), f"{original_class} → METAL", fill="white")
    else:
        final_cmd = CONFIG['class_mapping'].get(original_class.lower(), "IMYANDA")
        display_text = original_class
        is_metal_confirmed = False

    # Update GUI
    callbacks['on_result'](display_text, best_conf, best_img_display)
    callbacks['on_plot'](best_conf, best_class)
    callbacks['on_log'](f"Detected: {display_text} ({best_conf:.1%}) → {final_cmd}")

    # Send to Arduino
    send_serial(final_cmd)

    # Prepare API payload
    bin_a_pct, bin_b_pct = hw.get_bin_percentages()
    sensor_data = hw.get_latest()
    payload = {
        "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "waste_category": final_cmd,
        "confidence": best_conf,
        "is_metal": is_metal_confirmed,
        "is_hazardous": sensor_data["gas"],
        "processing_result": "processed",
        "waste_detected": True,
        "metal_detected": metal_detected_by_sensor,
        "gas_detected": sensor_data["gas"],
        "bin_a_capacity": bin_a_pct,
        "bin_b_capacity": bin_b_pct,
        "original_classification": original_class,
        "metal_sensor_override": metal_detected_by_sensor
    }

    # Send to cloud worker (non‑blocking)
    cloud_worker.add(payload)
    callbacks['on_log']("Data queued for upload")

    # Cleanup
    if video_path.exists():
        video_path.unlink()
    shutil.rmtree(temp_dir, ignore_errors=True)

    callbacks['on_status']("Ready")

# ================================
# 7. MODERN GUI
# ================================
class SmartWasteDashboard(ctk.CTk):
    def __init__(self):
        super().__init__()

        self.title("Smart Waste Management System")
        self.geometry("1200x800")
        ctk.set_appearance_mode("Dark")   # Modern dark theme
        ctk.set_default_color_theme("blue")

        # Initialize hardware, model, cloud worker
        self.hw = HardwareManager()
        self.model = YOLO(CONFIG['system']['model_path'])
        self.cloud_worker = CloudSyncWorker(CONFIG['api'])
        self.recording = False

        # Data for plots
        self.plot_data_y = deque(maxlen=20)
        self.plot_data_x = deque(maxlen=20)
        self.plot_counter = 0

        # Log messages
        self.log_messages = deque(maxlen=100)

        # Build UI
        self._setup_ui()

        # Start periodic updates
        self.update_sensors()
        self.check_ir_trigger()
        self.update_log_display()

        # Bind close event
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def _setup_ui(self):
        # Main container with tabs
        self.tabview = ctk.CTkTabview(self, anchor="nw")
        self.tabview.pack(fill="both", expand=True, padx=10, pady=10)

        # Tab 1: Dashboard
        self.tab_dashboard = self.tabview.add("Dashboard")
        self._build_dashboard_tab()

        # Tab 2: History (placeholder)
        self.tab_history = self.tabview.add("History")
        self._build_history_tab()

        # Tab 3: Settings
        self.tab_settings = self.tabview.add("Settings")
        self._build_settings_tab()

    def _build_dashboard_tab(self):
        # Use grid layout
        self.tab_dashboard.grid_columnconfigure(0, weight=2)
        self.tab_dashboard.grid_columnconfigure(1, weight=1)
        self.tab_dashboard.grid_rowconfigure(0, weight=3)
        self.tab_dashboard.grid_rowconfigure(1, weight=2)
        self.tab_dashboard.grid_rowconfigure(2, weight=1)

        # ---- Left column: Camera feed & result ----
        left_frame = ctk.CTkFrame(self.tab_dashboard, corner_radius=10)
        left_frame.grid(row=0, column=0, padx=10, pady=10, sticky="nsew")

        ctk.CTkLabel(left_frame, text="Detection Feed", font=ctk.CTkFont(size=18, weight="bold")).pack(pady=(10,5))
        self.lbl_camera = ctk.CTkLabel(left_frame, text="Waiting for object...", width=500, height=350,
                                        fg_color=("#2b2b2b", "#333333"), corner_radius=10)
        self.lbl_camera.pack(expand=True, fill="both", padx=10, pady=10)

        self.lbl_result = ctk.CTkLabel(left_frame, text="Last detect: None", font=ctk.CTkFont(size=20, weight="bold"))
        self.lbl_result.pack(pady=10)

        # Manual trigger button
        self.btn_manual = ctk.CTkButton(left_frame, text="Manual Trigger", command=self.manual_trigger,
                                         fg_color="#3498db", hover_color="#2980b9", height=40)
        self.btn_manual.pack(pady=10)

        # ---- Right column: Sensors & Status ----
        right_frame = ctk.CTkFrame(self.tab_dashboard, corner_radius=10)
        right_frame.grid(row=0, column=1, padx=10, pady=10, sticky="nsew")

        ctk.CTkLabel(right_frame, text="Bin Status", font=ctk.CTkFont(size=18, weight="bold")).pack(pady=(10,5))

        # Bin A
        bin_a_frame = ctk.CTkFrame(right_frame, fg_color="transparent")
        bin_a_frame.pack(fill="x", padx=20, pady=5)
        ctk.CTkLabel(bin_a_frame, text="Bin A (Recycle)", font=ctk.CTkFont(size=14)).pack(anchor="w")
        self.prog_bin_a = ctk.CTkProgressBar(bin_a_frame, height=20, corner_radius=5)
        self.prog_bin_a.pack(fill="x", pady=2)
        self.prog_bin_a.set(0)
        self.lbl_bin_a = ctk.CTkLabel(bin_a_frame, text="0%", font=ctk.CTkFont(size=12))
        self.lbl_bin_a.pack(anchor="e")

        # Bin B
        bin_b_frame = ctk.CTkFrame(right_frame, fg_color="transparent")
        bin_b_frame.pack(fill="x", padx=20, pady=5)
        ctk.CTkLabel(bin_b_frame, text="Bin B (General)", font=ctk.CTkFont(size=14)).pack(anchor="w")
        self.prog_bin_b = ctk.CTkProgressBar(bin_b_frame, height=20, corner_radius=5)
        self.prog_bin_b.pack(fill="x", pady=2)
        self.prog_bin_b.set(0)
        self.lbl_bin_b = ctk.CTkLabel(bin_b_frame, text="0%", font=ctk.CTkFont(size=12))
        self.lbl_bin_b.pack(anchor="e")

        # Sensors
        sensor_frame = ctk.CTkFrame(right_frame, fg_color="transparent")
        sensor_frame.pack(fill="x", padx=20, pady=10)

        # Metal sensor
        metal_frame = ctk.CTkFrame(sensor_frame, fg_color="transparent")
        metal_frame.pack(fill="x", pady=2)
        ctk.CTkLabel(metal_frame, text="Metal:", width=80).pack(side="left")
        self.lbl_metal = ctk.CTkLabel(metal_frame, text="SAFE", text_color="#2ecc71")
        self.lbl_metal.pack(side="left", padx=10)

        # Gas sensor
        gas_frame = ctk.CTkFrame(sensor_frame, fg_color="transparent")
        gas_frame.pack(fill="x", pady=2)
        ctk.CTkLabel(gas_frame, text="Gas:", width=80).pack(side="left")
        self.lbl_gas = ctk.CTkLabel(gas_frame, text="CLEAN", text_color="#2ecc71")
        self.lbl_gas.pack(side="left", padx=10)

        # IR status
        ir_frame = ctk.CTkFrame(sensor_frame, fg_color="transparent")
        ir_frame.pack(fill="x", pady=2)
        ctk.CTkLabel(ir_frame, text="IR Obstacle:", width=80).pack(side="left")
        self.lbl_ir = ctk.CTkLabel(ir_frame, text="No", text_color="#e74c3c")
        self.lbl_ir.pack(side="left", padx=10)

        # ---- Bottom: Performance Plot ----
        plot_frame = ctk.CTkFrame(self.tab_dashboard, corner_radius=10)
        plot_frame.grid(row=1, column=0, columnspan=2, padx=10, pady=10, sticky="nsew")

        ctk.CTkLabel(plot_frame, text="Model Confidence Trend", font=ctk.CTkFont(size=16, weight="bold")).pack(pady=5)

        # Matplotlib figure with dark theme
        self.fig, self.ax = plt.subplots(figsize=(10, 3), dpi=100)
        self.fig.patch.set_facecolor('#333333')
        self.ax.set_facecolor('#333333')
        self.ax.tick_params(colors='white')
        self.ax.spines['bottom'].set_color('white')
        self.ax.spines['left'].set_color('white')
        self.ax.spines['top'].set_color('#333333')
        self.ax.spines['right'].set_color('#333333')
        self.ax.set_ylim(0, 1.1)
        self.ax.set_xlabel("Detection #", color='white')
        self.ax.set_ylabel("Confidence", color='white')
        self.line, = self.ax.plot([], [], 'o-', color='#3498db', linewidth=2, markersize=4)
        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=10, pady=10)

        # ---- Log panel ----
        log_frame = ctk.CTkFrame(self.tab_dashboard, corner_radius=10)
        log_frame.grid(row=2, column=0, columnspan=2, padx=10, pady=10, sticky="nsew")

        ctk.CTkLabel(log_frame, text="System Log", font=ctk.CTkFont(size=14, weight="bold")).pack(anchor="w", padx=10, pady=5)
        self.log_textbox = ctk.CTkTextbox(log_frame, height=100, wrap="word")
        self.log_textbox.pack(fill="both", expand=True, padx=10, pady=10)

    def _build_history_tab(self):
        # Placeholder for future expansion
        label = ctk.CTkLabel(self.tab_history, text="History view coming soon...", font=ctk.CTkFont(size=20))
        label.pack(expand=True)

    def _build_settings_tab(self):
        # Placeholder for future expansion
        label = ctk.CTkLabel(self.tab_settings, text="Settings view coming soon...", font=ctk.CTkFont(size=20))
        label.pack(expand=True)

    # ========== Callbacks ==========
    def log_message(self, msg):
        """Add a timestamped message to the log and update UI via after()"""
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.log_messages.append(f"[{timestamp}] {msg}")
        # Schedule log update
        self.after(0, self.update_log_display)

    def update_log_display(self):
        """Refresh the log textbox"""
        self.log_textbox.delete("0.0", "end")
        for line in self.log_messages:
            self.log_textbox.insert("end", line + "\n")
        self.log_textbox.see("end")

    def update_gui_result(self, text, conf, img):
        """Thread‑safe GUI update for detection result"""
        def _update():
            if img:
                ctk_img = ctk.CTkImage(img, size=(500, 350))
                self.lbl_camera.configure(image=ctk_img, text="")
            else:
                self.lbl_camera.configure(image="", text="No detection")
            self.lbl_result.configure(text=f"{text} ({conf:.1%})")
        self.after(0, _update)

    def update_status(self, status):
        """Update status line (placeholder for now)"""
        self.log_message(f"Status: {status}")

    def update_plot(self, conf, label):
        """Add a point to the confidence plot"""
        self.plot_counter += 1
        self.plot_data_x.append(self.plot_counter)
        self.plot_data_y.append(conf)
        self.line.set_data(self.plot_data_x, self.plot_data_y)
        self.ax.set_xlim(max(0, self.plot_counter - 20), self.plot_counter + 1)
        self.canvas.draw_idle()

    # ========== Periodic sensor updates ==========
    def update_sensors(self):
        """Update sensor readings and progress bars"""
        data = self.hw.get_latest()
        fill_a, fill_b = self.hw.get_bin_percentages()

        # Update labels and progress bars
        self.prog_bin_a.set(fill_a / 100)
        self.lbl_bin_a.configure(text=f"{int(fill_a)}%")
        self.prog_bin_b.set(fill_b / 100)
        self.lbl_bin_b.configure(text=f"{int(fill_b)}%")

        # Metal
        if data['metal']:
            self.lbl_metal.configure(text="DETECTED", text_color="#e74c3c")
        else:
            self.lbl_metal.configure(text="SAFE", text_color="#2ecc71")

        # Gas
        if data['gas']:
            self.lbl_gas.configure(text="DANGER", text_color="#e74c3c")
        else:
            self.lbl_gas.configure(text="CLEAN", text_color="#2ecc71")

        # IR
        if data['ir']:
            self.lbl_ir.configure(text="Yes", text_color="#2ecc71")
        else:
            self.lbl_ir.configure(text="No", text_color="#e74c3c")

        self.after(500, self.update_sensors)

    def check_ir_trigger(self):
        """Poll IR sensor and start pipeline if triggered and not already recording"""
        if not self.recording and self.hw.get_latest()['ir']:
            self.start_detection_cycle()
        self.after(200, self.check_ir_trigger)

    def manual_trigger(self):
        """Manually start a detection cycle"""
        if not self.recording:
            self.start_detection_cycle()
        else:
            self.log_message("Already processing, please wait")

    def start_detection_cycle(self):
        self.recording = True
        self.log_message("IR triggered – starting detection")
        # Change button state
        self.btn_manual.configure(state="disabled", text="Processing...")

        # Build callbacks dict
        callbacks = {
            'on_status': self.update_status,
            'on_result': self.update_gui_result,
            'on_plot': self.update_plot,
            'on_log': self.log_message
        }

        # Run pipeline in background
        threading.Thread(target=self._run_pipeline, args=(callbacks,), daemon=True).start()

    def _run_pipeline(self, callbacks):
        try:
            process_pipeline(self.model, self.hw, callbacks, self.cloud_worker)
        except Exception as e:
            self.log_message(f"Pipeline error: {e}")
        finally:
            self.recording = False
            self.after(0, lambda: self.btn_manual.configure(state="normal", text="Manual Trigger"))

    def on_close(self):
        self.cloud_worker.stop()
        self.hw.cleanup()
        self.destroy()

# ================================
# 8. MAIN
# ================================
if __name__ == "__main__":
    init_db()  # ensure offline database exists
    app = SmartWasteDashboard()
    app.mainloop()
