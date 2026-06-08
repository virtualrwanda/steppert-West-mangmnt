#!/usr/bin/env python3
import os
os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
import threading
import time
import json
import requests
from collections import deque
from datetime import datetime

from picamera2 import Picamera2
import customtkinter as ctk
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from PIL import Image, ImageDraw, ImageFont
import numpy as np
from ultralytics import YOLO

# ================================
# 1. CONFIGURATION
# ================================
# -- API SETTINGS --
API_BASE_URL = "https://smartbin.mgrfcompany.rw/insert_data.php"

# -- GPIO PINS --
IR_OBSTACLE_PIN = 25
IR_OBSTACLE_ACTIVE_HIGH = True  # Set True if your IR module drives high when object is detected
BUZZER_PIN = 16
LED_PIN = 18
GAS_SENSOR_PIN = 27
METAL_SENSOR_PIN = 17

# ULN2003 Stepper Motor #1 Pins (Main Sorter - Rotary Table)
# GPIO17 (Pin 11) → IN1
# GPIO18 (Pin 12) → IN2
# GPIO27 (Pin 13) → IN3
# GPIO22 (Pin 15) → IN4


# ULN2003 Stepper Motor #2 Pins (Conveyor/Ejector)
# GPIO5 (Pin 29)  → IN1
# GPIO6 (Pin 31)  → IN2
# GPIO13 (Pin 33) → IN3
# GPIO19 (Pin 35) → IN4
STEPPER2_IN1 = 5   # Blue wire
STEPPER2_IN2 = 6   # Pink wire
STEPPER2_IN3 = 13  # Yellow wire
STEPPER2_IN4 = 19  # Orange wire

# Ultrasonic Sensors
BIN_TRIGa = 16
BIN_ECHOa = 20
PROXIMITY_TRIGb = 23
PROXIMITY_ECHOb = 24

# -- BIN DIMENSIONS (cm) --
BIN_EMPTY_HEIGHT_CM = 58.98
BIN_FULL_HEIGHT_CM = 8.0
BIN_EMPTY_HEIGHT_CMb = 38.98
BIN_FULL_HEIGHT_CMb = 8.0

# -- SYSTEM SETTINGS --
MODEL_PATH = "best.pt"
BAUD_RATE = 9600
NUM_CAPTURE_FRAMES = 3       # 3 frames is enough for best-of selection
CAPTURE_INTERVAL_S = 0.05    # 50 ms between frames — minimal wait

CLASS_MAPPING = {
    "metal": "METAL", "can": "METAL", "iron": "METAL",
    "plastic": "PLASTICS", "bottle": "PLASTICS",
    "trash": "IMYANDA", "waste": "IMYANDA"
}

# ================================
# 2. CLOUD SYNC FUNCTION
# ================================
def upload_data_to_cloud(payload):
    """Sends JSON data to the PHP API in a background thread with retry."""
    def _send():
        for attempt in range(3):
            try:
                print(f"☁️ Uploading data (attempt {attempt + 1})...")
                response = requests.post(
                    API_BASE_URL,
                    json=payload,
                    headers={"Content-Type": "application/json"},
                    timeout=10
                )
                if response.status_code == 200:
                    print(f"✅ Cloud Sync Success: {response.text[:80]}")
                    return
                else:
                    print(f"⚠️ Cloud Sync Error {response.status_code}: {response.text[:80]}")
            except Exception as e:
                print(f"❌ Cloud Connection Failed (attempt {attempt + 1}): {e}")
            if attempt < 2:
                time.sleep(2 ** attempt)  # 1s then 2s backoff

    threading.Thread(target=_send, daemon=True).start()

# ================================
# 3. HARDWARE MANAGER
# ================================
class HardwareManager:
    def __init__(self):
        self.gpio_available = False
        self.running = True
        
        # Shared Data Variables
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
            self.GPIO.setup(IR_OBSTACLE_PIN, self.GPIO.IN, pull_up_down=self.GPIO.PUD_DOWN)
            self.GPIO.setup(METAL_SENSOR_PIN, self.GPIO.IN, pull_up_down=self.GPIO.PUD_DOWN)
            self.GPIO.setup(GAS_SENSOR_PIN, self.GPIO.IN, pull_up_down=self.GPIO.PUD_DOWN)
            self.GPIO.setup(BIN_ECHOa, self.GPIO.IN)
            self.GPIO.setup(PROXIMITY_ECHOb, self.GPIO.IN)
            
            # Outputs
            self.GPIO.setup(BIN_TRIGa, self.GPIO.OUT)
            self.GPIO.setup(PROXIMITY_TRIGb, self.GPIO.OUT)
            self.GPIO.setup(BUZZER_PIN, self.GPIO.OUT)
            self.GPIO.setup(LED_PIN, self.GPIO.OUT)
            
            self.GPIO.setup(STEPPER1_IN1, self.GPIO.OUT)
            self.GPIO.setup(STEPPER1_IN2, self.GPIO.OUT)
            self.GPIO.setup(STEPPER1_IN3, self.GPIO.OUT)
            self.GPIO.setup(STEPPER1_IN4, self.GPIO.OUT)
            self.GPIO.setup(STEPPER2_IN1, self.GPIO.OUT)
            self.GPIO.setup(STEPPER2_IN2, self.GPIO.OUT)
            self.GPIO.setup(STEPPER2_IN3, self.GPIO.OUT)
            self.GPIO.setup(STEPPER2_IN4, self.GPIO.OUT)

            self.GPIO.output(BIN_TRIGa, False)
            self.GPIO.output(PROXIMITY_TRIGb, False)
            self.GPIO.output(STEPPER1_IN1, False)
            self.GPIO.output(STEPPER1_IN2, False)
            self.GPIO.output(STEPPER1_IN3, False)
            self.GPIO.output(STEPPER1_IN4, False)
            self.GPIO.output(STEPPER2_IN1, False)
            self.GPIO.output(STEPPER2_IN2, False)
            self.GPIO.output(STEPPER2_IN3, False)
            self.GPIO.output(STEPPER2_IN4, False)
            
            self.stepper_sequence = [
                [1, 0, 0, 0],
                [1, 1, 0, 0],
                [0, 1, 0, 0],
                [0, 1, 1, 0],
                [0, 0, 1, 0],
                [0, 0, 1, 1],
                [0, 0, 0, 1],
                [1, 0, 0, 1]
            ]
            self.step_delay = 0.002
            self.stepper1_pins = [STEPPER1_IN1, STEPPER1_IN2, STEPPER1_IN3, STEPPER1_IN4]
            self.stepper2_pins = [STEPPER2_IN1, STEPPER2_IN2, STEPPER2_IN3, STEPPER2_IN4]
            
            self.gpio_available = True
            print("✅ Hardware Initialized")
            
            self.thread = threading.Thread(target=self._sensor_loop, daemon=True)
            self.thread.start()
        except Exception as e:
            print(f"❌ GPIO Error: {e}")

    def _write_stepper_pins(self, pins, step_index):
        for pin, value in zip(pins, self.stepper_sequence[step_index]):
            self.GPIO.output(pin, value)

    def _move_stepper(self, pins, steps, direction=1):
        if not self.gpio_available or steps <= 0:
            return
        step_index = 0 if direction >= 0 else len(self.stepper_sequence) - 1
        for _ in range(steps):
            self._write_stepper_pins(pins, step_index)
            step_index = (step_index + direction) % len(self.stepper_sequence)
            time.sleep(self.step_delay)
        # Turn off coils after move to reduce heat
        for pin in pins:
            self.GPIO.output(pin, False)

    def sort_waste(self, category):
        if not self.gpio_available:
            return

        # Rough step positions for each bin category; calibrate for your mechanism.
        position_steps = {
            "METAL": 902,
            "PLASTICS":-902,
            "IMYANDA": 240
        }
        steps = position_steps.get(category, position_steps["IMYANDA"])
        self._move_stepper(self.stepper1_pins, steps, direction=1)

        # Optional eject/conveyor action for all sorted items.
        self._move_stepper(self.stepper2_pins, 40, direction=1)

    def _measure_distance(self, trig, echo):
        if not self.gpio_available: return 0.0
        self.GPIO.output(trig, True)
        time.sleep(0.00001)
        self.GPIO.output(trig, False)

        start = time.time()
        stop = time.time()
        timeout = time.time() + 0.04 

        while self.GPIO.input(echo) == 0:
            start = time.time()
            if start > timeout: return 0.0

        while self.GPIO.input(echo) == 1:
            stop = time.time()
            if stop > timeout: return 0.0

        elapsed = stop - start
        return (elapsed * 34300) / 2

    def _sensor_loop(self):
        while self.running and self.gpio_available:
            try:
                self.data["metal"] = (self.GPIO.input(METAL_SENSOR_PIN) == 0)
                ir_raw = self.GPIO.input(IR_OBSTACLE_PIN)
                self.data["ir"] = (ir_raw == 1) if IR_OBSTACLE_ACTIVE_HIGH else (ir_raw == 0)
                self.data["gas"] = (self.GPIO.input(GAS_SENSOR_PIN) == 0)
                
                self.data["dist_a"] = self._measure_distance(BIN_TRIGa, BIN_ECHOa)
                time.sleep(0.05)
                self.data["dist_b"] = self._measure_distance(PROXIMITY_TRIGb, PROXIMITY_ECHOb)
                
                time.sleep(0.1)
            except Exception as e:
                print(f"Sensor Loop Error: {e}")

    def get_latest(self):
        return self.data

    def get_bin_percentages(self):
        d = self.data
        fill_a = 0
        if d['dist_a'] > 0:
            fill_a = (BIN_EMPTY_HEIGHT_CM - d['dist_a']) / (BIN_EMPTY_HEIGHT_CM - BIN_FULL_HEIGHT_CM) * 100
            fill_a = max(0, min(100, fill_a))
            
        fill_b = 0
        if d['dist_b'] > 0:
            fill_b = (BIN_EMPTY_HEIGHT_CMb - d['dist_b']) / (BIN_EMPTY_HEIGHT_CMb - BIN_FULL_HEIGHT_CMb) * 100
            fill_b = max(0, min(100, fill_b))
            
        return round(fill_a, 2), round(fill_b, 2)

    def cleanup(self):
        self.running = False
        if self.gpio_available:
            self.GPIO.cleanup()

# ================================
# 4. SERIAL MANAGER & UTILS
# ================================
# Serial communication has been disabled because servo motors are removed.
# The classification pipeline now only updates the GUI and cloud API.

def _to_pil_mask(mask, target_size):
    if mask is None:
        return None
    if hasattr(mask, "cpu"):
        mask = mask.cpu().numpy()
    mask_arr = np.asarray(mask)
    if mask_arr.ndim == 3:
        mask_arr = mask_arr[0]
    if mask_arr.size == 0:
        return None
    mask_img = Image.fromarray((mask_arr > 0.5).astype(np.uint8) * 255, mode="L")
    if mask_img.size != target_size:
        mask_img = mask_img.resize(target_size, resample=Image.NEAREST)
    return mask_img


def _get_mask_from_result(results, target_size):
    if not hasattr(results, "masks") or results.masks is None:
        return None
    mask_data = getattr(results.masks, "data", None)
    return _to_pil_mask(mask_data, target_size)


def draw_overlay(img, text, conf, box_xyxy=None, mask=None):
    """Crop/mask the detected object region (real colors) then annotate."""
    if mask is not None:
        mask_img = _to_pil_mask(mask, img.size)
        if mask_img is not None:
            if box_xyxy is not None:
                x1, y1, x2, y2 = [int(v) for v in box_xyxy]
                W, H = img.size
                x1, y1 = max(0, x1), max(0, y1)
                x2, y2 = min(W, x2), min(H, y2)
                if x2 > x1 and y2 > y1:
                    img = img.crop((x1, y1, x2, y2))
                    mask_img = mask_img.crop((x1, y1, x2, y2))
            img = img.convert("RGBA")
            img.putalpha(mask_img)
    elif box_xyxy is not None:
        x1, y1, x2, y2 = [int(v) for v in box_xyxy]
        W, H = img.size
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(W, x2), min(H, y2)
        if x2 > x1 and y2 > y1:
            img = img.crop((x1, y1, x2, y2))

    draw = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)
    except:
        font = ImageFont.load_default()

    label = f"{text} {conf:.1%}"
    bbox = draw.textbbox((0, 0), label, font=font)
    w = bbox[2] - bbox[0] + 20
    h = bbox[3] - bbox[1] + 20

    draw.rectangle([10, 10, 10+w, 10+h], fill="#00ff00", outline="black", width=2)
    draw.text((20, 20), label, font=font, fill="black")
    return img

# ================================
# 5. PIPELINE LOGIC
# ================================
def process_pipeline(model, picam2, hw, update_gui_cb, update_plot_cb, done_cb=None):
    # 1. Capture frames from the already-running camera
    try:
        frames = []
        for _ in range(NUM_CAPTURE_FRAMES):
            arr = picam2.capture_array("main")   # explicit main stream — RGB888
            if arr.ndim == 2:                    # unexpected greyscale fallback
                arr = arr[:, :, None].repeat(3, axis=2)
            elif arr.shape[2] == 4:              # drop alpha if RGBA
                arr = arr[:, :, :3]
            frames.append(Image.fromarray(arr, mode="RGB"))
            time.sleep(CAPTURE_INTERVAL_S)
    except Exception as e:
        print(f"❌ Camera Error: {e}")
        update_gui_cb("Camera Error", 0.0, None)
        if done_cb: done_cb()
        return

    if not frames:
        update_gui_cb("Error: No Frames", 0.0, None)
        if done_cb: done_cb()
        return

    best_conf = 0.0
    best_class = "Unknown"
    best_img_display = frames[-1]

    # 2. Sensor data (informational only — YOLO always classifies)
    sensor_data = hw.get_latest()
    metal_detected_by_sensor = sensor_data["metal"]

    # Downscale for inference only — YOLO processes 640×360 instead of 1280×720
    infer_frames = [img.resize((640, 360), Image.BILINEAR) for img in frames]

    # Batch inference across all frames at once
    all_results = model.predict(infer_frames, conf=0.5, verbose=False, imgsz=640)
    for i, results in enumerate(all_results):
        c_name, c_conf, box_fullres = None, 0.0, None
        if hasattr(results, 'probs') and results.probs:
            c_name = results.names[results.probs.top1]
            c_conf = results.probs.top1conf.item()
        elif len(results.boxes) > 0:
            c_name = results.names[int(results.boxes.cls[0])]
            c_conf = results.boxes.conf[0].item()
            # Scale box from inference size (640×360) → full-res (1280×720)
            box = results.boxes.xyxy[0].cpu().numpy()
            orig_w, orig_h = frames[i].size
            sx = orig_w / infer_frames[i].width
            sy = orig_h / infer_frames[i].height
            box_fullres = [box[0]*sx, box[1]*sy, box[2]*sx, box[3]*sy]
        if c_name and c_conf > best_conf:
            best_conf = c_conf
            best_class = c_name
            # Use segmentation mask if available, otherwise crop with bounding box
            mask_img = _get_mask_from_result(results, frames[i].size)
            best_img_display = draw_overlay(
                frames[i].copy(), c_name, c_conf,
                box_xyxy=box_fullres,
                mask=mask_img
            )

    final_cmd = CLASS_MAPPING.get(best_class.lower(), "IMYANDA")
    display_text = best_class
    is_metal_confirmed = metal_detected_by_sensor

    if is_metal_confirmed and final_cmd != "METAL":
        final_cmd = "METAL"
        display_text = "Metal (Sensor Override)"

    # 3. Stepper sorting for detected category
    hw.sort_waste(final_cmd)

    # 4. GUI & plot updates
    if best_conf > 0:
        update_plot_cb(best_conf, best_class)

    update_gui_cb(display_text, best_conf, best_img_display)

    # 4. API Upload
    bin_a_pct, bin_b_pct = hw.get_bin_percentages()
    upload_data_to_cloud({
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
        "original_classification": best_class,
        "metal_sensor_active": metal_detected_by_sensor
    })

    if done_cb:
        done_cb()

# ================================
# 6. MAIN DASHBOARD GUI
# ================================
class SmartWasteDashboard(ctk.CTk):
    def __init__(self):
        super().__init__()
        
        self.title("Smart Waste Management System")
        self.geometry("1400x850")
        self.minsize(1200, 750)
        
        ctk.set_appearance_mode("Light")
        ctk.set_default_color_theme("blue")
        
        self.hw = HardwareManager()
        self.model = YOLO(MODEL_PATH)
        self.recording = False

        self.picam2 = Picamera2()
        cam_config = self.picam2.create_video_configuration(
            main={"size": (1280, 720), "format": "RGB888"},
            controls={
                "AwbEnable": True,           # auto white balance for true colors
                "AeEnable": True,            # auto exposure
                "Saturation": 1.0,           # natural saturation — no boost
                "Sharpness": 1.5,            # slight sharpness helps YOLO edges
                "Contrast": 1.1,             # mild contrast lift
                "ExposureValue": 0.0,        # no EV offset
                "NoiseReductionMode": 2,     # fast noise reduction
            }
        )
        self.picam2.configure(cam_config)
        self.picam2.start()
        time.sleep(3)   # allow AWB/AE to fully converge before first capture
        print("✅ Camera Initialized")
        
        self.plot_data_y = deque(maxlen=20)
        self.plot_data_x = deque(maxlen=20)
        self.plot_counter = 0
        self.last_ir_state = False
        self._setup_ui()
        self.update_sensors()
        self.after(100, self.check_ir_trigger)

    def _setup_ui(self):
        # Main layout
        self.grid_columnconfigure(0, weight=2)
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(0, weight=0)
        self.grid_rowconfigure(1, weight=3)
        self.grid_rowconfigure(2, weight=1)
        
        # Header
        self.frame_header = ctk.CTkFrame(self, fg_color="#1a73e8", height=80)
        self.frame_header.grid(row=0, column=0, columnspan=2, sticky="ew", padx=0, pady=0)
        self.frame_header.grid_columnconfigure(0, weight=1)

        header_title = ctk.CTkLabel(self.frame_header, text="🔄 Smart Waste Management System",
                                    font=("Helvetica", 24, "bold"), text_color="white")
        header_title.pack(anchor="w", padx=30, pady=15)

        # Main content area
        self.frame_main = ctk.CTkFrame(self, fg_color="#f0f2f5")
        self.frame_main.grid(row=1, column=0, columnspan=2, sticky="nsew", padx=12, pady=12)
        self.frame_main.grid_columnconfigure(0, weight=2)
        self.frame_main.grid_columnconfigure(1, weight=1)
        self.frame_main.grid_rowconfigure(0, weight=1)

        # LEFT PANEL - Video & Analysis
        self.frame_left = ctk.CTkFrame(self.frame_main, fg_color="white", corner_radius=12)
        self.frame_left.grid(row=0, column=0, sticky="nsew", padx=(0, 12), pady=0)
        self.frame_left.grid_columnconfigure(0, weight=1)
        self.frame_left.grid_rowconfigure(1, weight=1)

        # Video section
        ctk.CTkLabel(self.frame_left, text="📹 Detection Feed", font=("Helvetica", 14, "bold"),
                     text_color="#1a73e8").grid(row=0, column=0, sticky="w", padx=20, pady=(15, 10))

        self.lbl_camera = ctk.CTkLabel(self.frame_left, text="🔍 Waiting for object...",
                                       width=500, height=280, fg_color="#e8ecf0",
                                       text_color="#888888", font=("Helvetica", 12),
                                       corner_radius=8)
        self.lbl_camera.grid(row=1, column=0, sticky="nsew", padx=15, pady=(0, 15))

        # Detection result
        self.lbl_result = ctk.CTkLabel(self.frame_left, text="Last Detection: None",
                                       font=("Helvetica", 16, "bold"), text_color="#27ae60",
                                       bg_color="transparent")
        self.lbl_result.grid(row=2, column=0, sticky="ew", padx=15, pady=(0, 15))

        # RIGHT PANEL - Charts & Status
        self.frame_right = ctk.CTkFrame(self.frame_main, fg_color="white", corner_radius=12)
        self.frame_right.grid(row=0, column=1, sticky="nsew", padx=0, pady=0)
        self.frame_right.grid_columnconfigure(0, weight=1)
        self.frame_right.grid_rowconfigure(0, weight=1)

        # Chart section
        ctk.CTkLabel(self.frame_right, text="📊 Performance", font=("Helvetica", 14, "bold"),
                     text_color="#1a73e8").pack(anchor="w", padx=20, pady=(15, 10))

        self.fig, self.ax = plt.subplots(figsize=(4.5, 2.8), dpi=100)
        self.fig.patch.set_facecolor('white')
        self.ax.set_facecolor('#f8f9fa')
        self.ax.tick_params(axis='x', colors='#555555', labelsize=8)
        self.ax.tick_params(axis='y', colors='#555555', labelsize=8)
        self.ax.spines['bottom'].set_color('#cccccc')
        self.ax.spines['left'].set_color('#cccccc')
        self.ax.spines['top'].set_visible(False)
        self.ax.spines['right'].set_visible(False)
        self.line, = self.ax.plot([], [], 'o-', color='#1a73e8', linewidth=2.5, markersize=5)
        self.ax.set_ylim(0, 1.1)
        self.ax.set_ylabel('Confidence', color='#555555', fontsize=9)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.frame_right)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=15, pady=(0, 15))

        # BOTTOM PANEL - Sensor Status
        self.frame_sensors = ctk.CTkFrame(self, fg_color="white", corner_radius=12)
        self.frame_sensors.grid(row=2, column=0, columnspan=2, sticky="ew", padx=12, pady=(0, 12))
        self.frame_sensors.grid_columnconfigure((0, 1, 2, 3, 4), weight=1)

        ctk.CTkLabel(self.frame_sensors, text="📊 System Status", font=("Helvetica", 12, "bold"),
                     text_color="#1a73e8").grid(row=0, column=0, columnspan=5, sticky="w", padx=15, pady=(12, 8))
        
        self.create_sensor_card("♻️ BIN A", "0%", "#ff9500", 0, self.frame_sensors) 
        self.create_sensor_card("🗑️ BIN B", "0%", "#ff3b30", 1, self.frame_sensors) 
        self.create_sensor_card("⚡ METAL", "SAFE", "#34c759", 2, self.frame_sensors) 
        self.create_sensor_card("☠️ GAS", "CLEAN", "#0a84ff", 3, self.frame_sensors)
        self.create_sensor_card("📡 IR", "CLEAR", "#8e8eff", 4, self.frame_sensors)

    def create_sensor_card(self, title, value, color, col_idx, parent):
        card = ctk.CTkFrame(parent, fg_color="#f8f9fa", border_width=2, border_color=color, corner_radius=8)
        card.grid(row=1, column=col_idx, padx=8, pady=(0, 12), sticky="ew")

        ctk.CTkLabel(card, text=title, font=("Helvetica", 11, "bold"), text_color="gray30").pack(pady=(10, 4))
        
        lbl = ctk.CTkLabel(card, text=value, font=("Helvetica", 22, "bold"), text_color=color)
        lbl.pack(pady=(4, 10))
        
        if "BIN A" in title: self.lbl_bin_a = lbl
        elif "BIN B" in title: self.lbl_bin_b = lbl
        elif "METAL" in title: self.lbl_metal = lbl
        elif "GAS" in title: self.lbl_gas = lbl
        elif "IR" in title: self.lbl_ir = lbl

    def update_plot(self, conf, label):
        self.plot_counter += 1
        self.plot_data_x.append(self.plot_counter)
        self.plot_data_y.append(conf)
        self.line.set_data(self.plot_data_x, self.plot_data_y)
        self.ax.set_xlim(max(0, self.plot_counter - 20), self.plot_counter + 1)
        self.ax.set_title(f"Detection: {label}", color="#888888", fontsize=10, pad=8)
        self.canvas.draw()

    def update_gui_result(self, text, conf, img):
        status_symbol = "✅" if conf > 0.7 else "⚠️"
        self.lbl_result.configure(text=f"{status_symbol} {text.upper()} ({conf:.0%})")
        
        if text == "Metal (Sensor Override)":
            self.lbl_result.configure(text_color="#ff3b30")
        elif conf > 0.8:
            self.lbl_result.configure(text_color="#34c759")
        else:
            self.lbl_result.configure(text_color="#ff9500")
            
        if img:
            ctk_img = ctk.CTkImage(img, size=(500, 280))
            self.lbl_camera.configure(image=ctk_img, text="")

    def check_ir_trigger(self):
        readings = self.hw.get_latest()
        current_ir = readings['ir']
        if not self.recording and current_ir and not self.last_ir_state:
            self.start_detection_cycle()
        self.last_ir_state = current_ir
        self.after(100, self.check_ir_trigger)

    def start_detection_cycle(self):
        self.recording = True
        self.lbl_result.configure(text="🔄 ANALYZING...", text_color="#ff9500")
        threading.Thread(
            target=process_pipeline,
            args=(self.model, self.picam2, self.hw,
                  self.update_gui_result, self.update_plot),
            kwargs={"done_cb": lambda: setattr(self, "recording", False)},
            daemon=True
        ).start()

    def update_sensors(self):
        fill_a, fill_b = self.hw.get_bin_percentages()
        data = self.hw.get_latest()

        metal_color = "#ff3b30" if data['metal'] else "#34c759"
        metal_text = "⚠️ DETECTED" if data['metal'] else "✅ SAFE"
        self.lbl_metal.configure(text=metal_text, text_color=metal_color)

        gas_color = "#ff3b30" if data['gas'] else "#0a84ff"
        gas_text = "⚠️ DANGER" if data['gas'] else "✅ CLEAN"
        self.lbl_gas.configure(text=gas_text, text_color=gas_color)

        ir_color = "#ff9500" if data['ir'] else "#34c759"
        ir_text = "OBJECT" if data['ir'] else "CLEAR"
        self.lbl_ir.configure(text=ir_text, text_color=ir_color)

        fill_a_color = "#ff3b30" if fill_a > 80 else "#ff9500" if fill_a > 50 else "#34c759"
        fill_b_color = "#ff3b30" if fill_b > 80 else "#ff9500" if fill_b > 50 else "#34c759"
        
        self.lbl_bin_a.configure(text=f"{int(fill_a)}%", text_color=fill_a_color)
        self.lbl_bin_b.configure(text=f"{int(fill_b)}%", text_color=fill_b_color)

        self.after(500, self.update_sensors)
        
    def on_close(self):
        self.hw.cleanup()
        try:
            self.picam2.stop()
            self.picam2.close()
        except Exception:
            pass
        self.destroy()

if __name__ == "__main__":
    app = SmartWasteDashboard()
    app.protocol("WM_DELETE_WINDOW", app.on_close)
    app.mainloop()