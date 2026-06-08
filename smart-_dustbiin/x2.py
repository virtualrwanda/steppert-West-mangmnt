#!/usr/bin/env python3
"""
Smart Waste Management System – Motor control identical to test script.
Both motors work. Second motor is called for PLASTICS and IMYANDA.
"""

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

try:
    import RPi.GPIO as GPIO
    GPIO_AVAILABLE = True
except ImportError:
    GPIO_AVAILABLE = False
    print("⚠️ RPi.GPIO not found – simulation mode")

# ========== CONFIGURATION ==========
API_BASE_URL = "https://smartbin.mgrfcompany.rw/insert_data.php"

# ==================== MOTOR 1 PINS (exactly as test script) ====================
IN1 = 17
IN2 = 18
IN3 = 27
IN4 = 22

# ==================== MOTOR 2 PINS ====================
STEPPER2_IN1 = 5
STEPPER2_IN2 = 6
STEPPER2_IN3 = 13
STEPPER2_IN4 = 19

# Ultrasonic sensors – moved to free pins (no conflict with motors)
BIN_TRIGa = 20
BIN_ECHOa = 21
PROXIMITY_TRIGb = 23
PROXIMITY_ECHOb = 24

# Other sensors – moved to avoid motor pins
IR_OBSTACLE_PIN = 25
IR_OBSTACLE_ACTIVE_HIGH = True
BUZZER_PIN = 10
LED_PIN = 16          # moved from 18
GAS_SENSOR_PIN = 26   # moved from 27
METAL_SENSOR_PIN = 4  # moved from 17

# Bin dimensions
BIN_EMPTY_HEIGHT_CM = 58.98
BIN_FULL_HEIGHT_CM = 8.0
BIN_EMPTY_HEIGHT_CMb = 38.98
BIN_FULL_HEIGHT_CMb = 8.0

MODEL_PATH = "best.pt"
NUM_CAPTURE_FRAMES = 3
CAPTURE_INTERVAL_S = 0.05

CLASS_MAPPING = {
    "metal": "METAL", "can": "METAL", "iron": "METAL",
    "plastic": "PLASTICS", "bottle": "PLASTICS",
    "IMYANDA": "IMYANDA", "waste": "IMYANDA"
}

# ========== CLOUD SYNC ==========
def upload_data_to_cloud(payload):
    def _send():
        for attempt in range(3):
            try:
                r = requests.post(API_BASE_URL, json=payload,
                                  headers={"Content-Type": "application/json"},
                                  timeout=10)
                if r.status_code == 200:
                    print("☁️ Cloud upload successful")
                    return
                else:
                    print(f"⚠️ Cloud attempt {attempt+1} failed: {r.status_code}")
            except Exception as e:
                print(f"❌ Cloud error: {e}")
            time.sleep(2 ** attempt)
    threading.Thread(target=_send, daemon=True).start()

# ========== HARDWARE MANAGER (EXACT motor control from test script) ==========
class HardwareManager:
    def __init__(self):
        self.gpio_available = GPIO_AVAILABLE
        self.running = True
        self.data = {"metal": False, "gas": False, "ir": False,
                     "dist_a": 0.0, "dist_b": 0.0}

        if not self.gpio_available:
            print("⚠️ Running without GPIO")
            return

        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        # Setup motor pins exactly as in test script
        self.pins1 = [IN1, IN2, IN3, IN4]
        for pin in self.pins1:
            GPIO.setup(pin, GPIO.OUT)
            GPIO.output(pin, 0)

        self.pins2 = [STEPPER2_IN1, STEPPER2_IN2, STEPPER2_IN3, STEPPER2_IN4]
        for pin in self.pins2:
            GPIO.setup(pin, GPIO.OUT)
            GPIO.output(pin, 0)

        # Half-step sequence (same)
        self.sequence = [
            [1,0,0,0], [1,1,0,0], [0,1,0,0], [0,1,1,0],
            [0,0,1,0], [0,0,1,1], [0,0,0,1], [1,0,0,1]
        ]

        # Positions (same as test script)
        self.POSITIONS1 = {"METAL_WASTE": -812, "PLASTIC": 812}
        self.POSITIONS2 = {"IMYANDA": 812, "PLASTIC": -812}
        self.POSITIONSx = {"IMYANDA": 812, "PLASTIC": -812}
        # Global state variables
        self.current_pos1 = 0
        self.current_pos2 = 0
        self.current_step_index1 = 0
        self.current_step_index2 = 0

        # Setup other GPIO (sensors)
        GPIO.setup(IR_OBSTACLE_PIN, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
        GPIO.setup(METAL_SENSOR_PIN, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
        GPIO.setup(GAS_SENSOR_PIN, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
        GPIO.setup(BIN_ECHOa, GPIO.IN)
        GPIO.setup(PROXIMITY_ECHOb, GPIO.IN)

        GPIO.setup(BIN_TRIGa, GPIO.OUT)
        GPIO.setup(PROXIMITY_TRIGb, GPIO.OUT)
        GPIO.setup(BUZZER_PIN, GPIO.OUT)
        GPIO.setup(LED_PIN, GPIO.OUT)

        # Start sensor reading thread
        self.sensor_thread = threading.Thread(target=self._sensor_loop, daemon=True)
        self.sensor_thread.start()
        print("✅ Hardware initialized (motors & sensors)")

    # ---------- Exact motor functions from test script ----------
    def release_motor(self, pins):
        for pin in pins:
            GPIO.output(pin, 0)

    def set_step(self, pins, step_index):
        step = self.sequence[step_index % len(self.sequence)]
        for i in range(4):
            GPIO.output(pins[i], step[i])

    def move_steps(self, pins, steps, delay=0.002):
        if pins == self.pins1:
            step_idx = self.current_step_index1
        else:
            step_idx = self.current_step_index2

        if steps == 0:
            print("  (0 steps – no movement)")
            return

        direction = 1 if steps > 0 else -1
        for _ in range(abs(steps)):
            step_idx = (step_idx + direction) % len(self.sequence)
            self.set_step(pins, step_idx)
            time.sleep(delay)

        if pins == self.pins1:
            self.current_step_index1 = step_idx
        else:
            self.current_step_index2 = step_idx

        self.release_motor(pins)

    def move_to(self, pins, positions_dict, target, current_pos_var):
        if target not in positions_dict:
            print(f"Invalid position. Options: {list(positions_dict.keys())}")
            return current_pos_var
        target_steps = positions_dict[target]
        steps_needed = target_steps - current_pos_var
        print(f"Moving {'first' if pins==self.pins1 else 'second'} motor to {target}: {steps_needed} steps")
        self.move_steps(pins, steps_needed)
        return target_steps

    def move_first_motor_and_return(self, target):
        """Move motor 1 to target, then return to 0 (home)."""
        new_pos = self.move_to(self.pins1, self.POSITIONS1, target, self.current_pos1)
        if new_pos is not None:
            self.current_pos1 = new_pos
            if self.current_pos1 != 0:
                print("Returning motor 1 to initial position (0) ...")
                self.move_steps(self.pins1, -self.current_pos1)
                self.current_pos1 = 0

    def move_second_motor_and_return(self, target):
        """Move motor 2 to target, then return to 0 (home)."""
        new_pos = self.move_to(self.pins2, self.POSITIONS2, target, self.current_pos2)
        if new_pos is not None:
            self.current_pos2 = new_pos
            if self.current_pos2 != 0:
                print("Returning motor 2 to initial position (0) ...")
                self.move_steps(self.pins2, -self.current_pos2)
                self.current_pos2 = 0
    def move_second_motor_and_returnx(self, target):
        """Move motor 2 to target, then return to 0 (home)."""
        new_pos = self.move_to(self.pins2, self.POSITIONSx, target, self.current_pos2)
        if new_pos is not None:
            self.current_pos2 = new_pos
            if self.current_pos2 != 0:
                print("Returning motor 2 to initial position (0) ...")
                self.move_steps(self.pins2, -self.current_pos2)
                self.current_pos2 = 0

    def combined_sequence(self, trigger):
        """
        Trigger is either "PLASTIC" or "IMYANDA".
        Exactly as in test script.
        """
        # Step 1: Move first motor to PLASTIC and return
        print("Moving first motor to NOT METAL (plastic position) and returning...")
        self.move_first_motor_and_return("PLASTIC")

        # Step 2: Wait 4 seconds
        print("Waiting 4 seconds...")
        time.sleep(4)

        # Step 3: Execute second motor based on trigger
        if trigger == "PLASTIC":
            print("Now executing second motor for PLASTIC...")
            self.move_second_motor_and_return("PLASTIC")
        elif trigger == "IMYANDA":
            print("Now executing second motor for IMYANDA...")
            self.move_second_motor_and_returnx("IMYANDA")

    # ---------- Sorting interface (called from pipeline) ----------
    def sort_waste(self, category):
        """Map waste category to motor actions exactly as in test script."""
        if not self.gpio_available:
            return
        print(f"🔄 SORTING: {category}")
        if category == "METAL":
            self.move_first_motor_and_return("METAL_WASTE")
        elif category == "PLASTICS":
            self.combined_sequence("PLASTIC")
        elif category == "IMYANDA":
            self.combined_sequence("IMYANDA")
        else:
            print(f"❌ Unknown category {category}")
            return

        # Brief beep
        GPIO.output(BUZZER_PIN, True)
        time.sleep(0.1)
        GPIO.output(BUZZER_PIN, False)

    # ---------- Sensor functions ----------
    def _measure_distance(self, trig, echo):
        if not self.gpio_available:
            return 0.0
        GPIO.output(trig, True)
        time.sleep(0.00001)
        GPIO.output(trig, False)

        start = time.time()
        stop = start
        timeout = start + 0.04

        while GPIO.input(echo) == 0:
            start = time.time()
            if start > timeout:
                return 0.0
        while GPIO.input(echo) == 1:
            stop = time.time()
            if stop > timeout:
                return 0.0

        elapsed = stop - start
        return (elapsed * 34300) / 2

    def _sensor_loop(self):
        while self.running and self.gpio_available:
            try:
                self.data["metal"] = (GPIO.input(METAL_SENSOR_PIN) == 1)
                ir_raw = GPIO.input(IR_OBSTACLE_PIN)
                self.data["ir"] = (ir_raw == 1) if IR_OBSTACLE_ACTIVE_HIGH else (ir_raw == 0)
                self.data["gas"] = (GPIO.input(GAS_SENSOR_PIN) == 0)

                self.data["dist_a"] = self._measure_distance(BIN_TRIGa, BIN_ECHOa)
                time.sleep(0.05)
                self.data["dist_b"] = self._measure_distance(PROXIMITY_TRIGb, PROXIMITY_ECHOb)

                time.sleep(0.1)
            except Exception as e:
                print(f"Sensor loop error: {e}")

    def get_latest(self):
        return self.data

    def get_bin_percentages(self):
        d = self.data
        fill_a = 0.0
        if d['dist_a'] > 0:
            fill_a = (BIN_EMPTY_HEIGHT_CM - d['dist_a']) / (BIN_EMPTY_HEIGHT_CM - BIN_FULL_HEIGHT_CM) * 100
            fill_a = max(0.0, min(100.0, fill_a))

        fill_b = 0.0
        if d['dist_b'] > 0:
            fill_b = (BIN_EMPTY_HEIGHT_CMb - d['dist_b']) / (BIN_EMPTY_HEIGHT_CMb - BIN_FULL_HEIGHT_CMb) * 100
            fill_b = max(0.0, min(100.0, fill_b))

        return round(fill_a, 2), round(fill_b, 2)

    def cleanup(self):
        self.running = False
        if self.gpio_available:
            self.release_motor(self.pins1)
            self.release_motor(self.pins2)
            GPIO.cleanup()
            print("GPIO cleaned up")

# ========== YOLO UTILITIES (unchanged) ==========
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
    return _to_pil_mask(results.masks.data, target_size)

def draw_overlay(img, text, conf, box_xyxy=None, mask=None):
    img_copy = img.copy()
    draw = ImageDraw.Draw(img_copy)
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 24)
    except:
        font = ImageFont.load_default()
    label = f"{text} {conf:.1%}"
    bbox = draw.textbbox((0,0), label, font=font)
    w = bbox[2]-bbox[0]+20
    h = bbox[3]-bbox[1]+20
    draw.rectangle([10,10,10+w,10+h], fill="#00ff00", outline="black", width=2)
    draw.text((20,20), label, font=font, fill="black")
    if box_xyxy:
        x1,y1,x2,y2 = [int(v) for v in box_xyxy]
        draw.rectangle([x1,y1,x2,y2], outline="red", width=3)
    if mask:
        mask_img = _to_pil_mask(mask, img_copy.size)
        if mask_img:
            img_copy = img_copy.convert("RGBA")
            img_copy.putalpha(mask_img.convert("L"))
    return img_copy

# ========== DETECTION PIPELINE (thread‑safe) ==========
def process_pipeline(model, picam2, hw, app, update_gui_cb, update_plot_cb, done_cb=None):
    try:
        frames = []
        for _ in range(NUM_CAPTURE_FRAMES):
            arr = picam2.capture_array("main")
            if arr.ndim == 2:
                arr = arr[:,:,None].repeat(3, axis=2)
            elif arr.shape[2] == 4:
                arr = arr[:,:,:3]
            frames.append(Image.fromarray(arr, mode="RGB"))
            time.sleep(CAPTURE_INTERVAL_S)
    except Exception as e:
        print(f"Camera error: {e}")
        if done_cb: app.after(0, done_cb)
        return

    if not frames:
        if done_cb: app.after(0, done_cb)
        return

    best_conf, best_class, best_img = 0.0, "Unknown", frames[-1]
    sensor_data = hw.get_latest()
    metal_sensor = sensor_data["metal"]

    infer_frames = [img.resize((640,360), Image.BILINEAR) for img in frames]
    all_results = model.predict(infer_frames, conf=0.5, verbose=False, imgsz=640)

    for i, res in enumerate(all_results):
        c_name, c_conf, box = None, 0.0, None
        if hasattr(res, 'probs') and res.probs:
            c_name = res.names[res.probs.top1]
            c_conf = res.probs.top1conf.item()
        elif len(res.boxes) > 0:
            c_name = res.names[int(res.boxes.cls[0])]
            c_conf = res.boxes.conf[0].item()
            box = res.boxes.xyxy[0].cpu().numpy()
            orig_w, orig_h = frames[i].size
            sx, sy = orig_w / infer_frames[i].width, orig_h / infer_frames[i].height
            box = [box[0]*sx, box[1]*sy, box[2]*sx, box[3]*sy]
        if c_name and c_conf > best_conf:
            best_conf, best_class = c_conf, c_name
            mask_img = _get_mask_from_result(res, frames[i].size)
            best_img = draw_overlay(frames[i].copy(), c_name, c_conf, box_xyxy=box, mask=mask_img)

    final_cmd = CLASS_MAPPING.get(best_class.lower(), "IMYANDA")
    display = best_class
    if metal_sensor and final_cmd != "METAL":
        final_cmd, display = "METAL", "Metal (Sensor Override)"

    hw.sort_waste(final_cmd)   # motor control, blocking but OK in thread

    app.after(0, lambda: update_gui_cb(display, best_conf, best_img))
    app.after(0, lambda: update_plot_cb(best_conf, best_class))

    bin_a, bin_b = hw.get_bin_percentages()
    upload_data_to_cloud({
        "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "waste_category": final_cmd,
        "confidence": best_conf,
        "is_metal": metal_sensor,
        "is_hazardous": sensor_data["gas"],
        "bin_a_capacity": bin_a,
        "bin_b_capacity": bin_b,
        "original_classification": best_class
    })
    if done_cb: app.after(0, done_cb)

# ========== MAIN DASHBOARD GUI ==========
class SmartWasteDashboard(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("Smart Waste Management System")
        self.geometry("1400x850")
        ctk.set_appearance_mode("Light")
        ctk.set_default_color_theme("blue")

        self.hw = HardwareManager()
        self.model = YOLO(MODEL_PATH)
        self.recording = False

        self.picam2 = Picamera2()
        cam_config = self.picam2.create_video_configuration(
            main={"size": (1280,720), "format": "RGB888"},
            controls={"AwbEnable": True, "AeEnable": True, "Saturation": 1.0,
                      "Sharpness": 1.5, "Contrast": 1.1}
        )
        self.picam2.configure(cam_config)
        self.picam2.start()
        time.sleep(3)

        self.plot_x = deque(maxlen=20)
        self.plot_y = deque(maxlen=20)
        self.plot_counter = 0
        self.last_ir = False

        self._setup_ui()
        self.update_sensors()
        self.after(100, self.check_ir)

    def _setup_ui(self):
        self.grid_columnconfigure(0, weight=2)
        self.grid_columnconfigure(1, weight=1)
        self.grid_rowconfigure(0, weight=0)
        self.grid_rowconfigure(1, weight=3)
        self.grid_rowconfigure(2, weight=1)

        # Header
        header = ctk.CTkFrame(self, fg_color="#1a73e8", height=80)
        header.grid(row=0, column=0, columnspan=2, sticky="ew")
        ctk.CTkLabel(header, text="🔄 Smart Waste Management System",
                     font=("Helvetica",24,"bold"), text_color="white").pack(anchor="w", padx=30, pady=15)

        # Main area
        main = ctk.CTkFrame(self, fg_color="#f0f2f5")
        main.grid(row=1, column=0, columnspan=2, sticky="nsew", padx=12, pady=12)
        main.grid_columnconfigure(0, weight=2)
        main.grid_columnconfigure(1, weight=1)
        main.grid_rowconfigure(0, weight=1)

        # Left panel (camera)
        left = ctk.CTkFrame(main, fg_color="white", corner_radius=12)
        left.grid(row=0, column=0, sticky="nsew", padx=(0,12))
        left.grid_columnconfigure(0, weight=1)
        left.grid_rowconfigure(1, weight=1)
        ctk.CTkLabel(left, text="📹 Detection Feed", font=("Helvetica",14,"bold"),
                     text_color="#1a73e8").grid(row=0, column=0, sticky="w", padx=20, pady=(15,10))
        self.lbl_camera = ctk.CTkLabel(left, text="🔍 Waiting...", width=500, height=280,
                                       fg_color="#e8ecf0", corner_radius=8)
        self.lbl_camera.grid(row=1, column=0, sticky="nsew", padx=15, pady=(0,15))
        self.lbl_result = ctk.CTkLabel(left, text="Last Detection: None",
                                       font=("Helvetica",16,"bold"), text_color="#27ae60")
        self.lbl_result.grid(row=2, column=0, sticky="ew", padx=15, pady=(0,15))

        # Right panel (plot)
        right = ctk.CTkFrame(main, fg_color="white", corner_radius=12)
        right.grid(row=0, column=1, sticky="nsew")
        right.grid_columnconfigure(0, weight=1)
        right.grid_rowconfigure(0, weight=1)
        ctk.CTkLabel(right, text="📊 Performance", font=("Helvetica",14,"bold"),
                     text_color="#1a73e8").pack(anchor="w", padx=20, pady=(15,10))
        self.fig, self.ax = plt.subplots(figsize=(4.5,2.8), dpi=100)
        self.fig.patch.set_facecolor('white')
        self.ax.set_facecolor('#f8f9fa')
        self.ax.tick_params(axis='x', colors='#555', labelsize=8)
        self.ax.tick_params(axis='y', colors='#555', labelsize=8)
        self.ax.spines['bottom'].set_color('#ccc')
        self.ax.spines['left'].set_color('#ccc')
        self.ax.spines['top'].set_visible(False)
        self.ax.spines['right'].set_visible(False)
        self.line, = self.ax.plot([], [], 'o-', color='#1a73e8', linewidth=2.5, markersize=5)
        self.ax.set_ylim(0,1.1)
        self.ax.set_ylabel('Confidence', color='#555', fontsize=9)
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=15, pady=(0,15))

        # Bottom panel (sensors)
        sensors = ctk.CTkFrame(self, fg_color="white", corner_radius=12)
        sensors.grid(row=2, column=0, columnspan=2, sticky="ew", padx=12, pady=(0,12))
        sensors.grid_columnconfigure((0,1,2,3,4), weight=1)
        ctk.CTkLabel(sensors, text="📊 System Status", font=("Helvetica",12,"bold"),
                     text_color="#1a73e8").grid(row=0, column=0, columnspan=5, sticky="w", padx=15, pady=(12,8))

        self.create_sensor_card(sensors, "♻️ BIN A", "0%", "#ff9500", 0)
        self.create_sensor_card(sensors, "🗑️ BIN B", "0%", "#ff3b30", 1)
        self.create_sensor_card(sensors, "⚡ METAL", "no metal", "#34c759", 2)
        self.create_sensor_card(sensors, "☠️ GAS", "CLEAN", "#0a84ff", 3)
        self.create_sensor_card(sensors, "📡 IR", "CLEAR", "#8e8eff", 4)

        # === MANUAL TEST BUTTON FOR MOTOR 2 ===
        test_btn = ctk.CTkButton(sensors, text="🔧 Test Motor2", command=self.test_motor2,
                                 fg_color="#ff9500", width=120)
        test_btn.grid(row=2, column=2, padx=10, pady=5)

    def test_motor2(self):
        """Manually test second motor (PLASTIC eject)"""
        if self.recording:
            print("System busy, try later")
            return
        print("Manual test: moving Motor 2 to PLASTIC and back")
        threading.Thread(target=self.hw.move_second_motor_and_return, args=("PLASTIC",), daemon=True).start()

    def create_sensor_card(self, parent, title, value, color, col):
        card = ctk.CTkFrame(parent, fg_color="#f8f9fa", border_width=2,
                            border_color=color, corner_radius=8)
        card.grid(row=1, column=col, padx=8, pady=(0,12), sticky="ew")
        ctk.CTkLabel(card, text=title, font=("Helvetica",11,"bold"), text_color="gray30").pack(pady=(10,4))
        lbl = ctk.CTkLabel(card, text=value, font=("Helvetica",22,"bold"), text_color=color)
        lbl.pack(pady=(4,10))
        if "BIN A" in title: self.lbl_bin_a = lbl
        elif "BIN B" in title: self.lbl_bin_b = lbl
        elif "METAL" in title: self.lbl_metal = lbl
        elif "GAS" in title: self.lbl_gas = lbl
        elif "IR" in title: self.lbl_ir = lbl

    def update_plot(self, conf, label):
        self.plot_counter += 1
        self.plot_x.append(self.plot_counter)
        self.plot_y.append(conf)
        self.line.set_data(self.plot_x, self.plot_y)
        self.ax.set_xlim(max(0, self.plot_counter-20), self.plot_counter+1)
        self.ax.set_title(f"Detection: {label}", color="#888", fontsize=10, pad=8)
        self.canvas.draw()

    def update_gui_result(self, text, conf, img):
        symbol = "✅" if conf > 0.7 else "⚠️"
        self.lbl_result.configure(text=f"{symbol} {text.upper()} ({conf:.0%})")
        if text == "Metal (Sensor Override)":
            self.lbl_result.configure(text_color="#ff3b30")
        elif conf > 0.8:
            self.lbl_result.configure(text_color="#34c759")
        else:
            self.lbl_result.configure(text_color="#ff9500")
        if img:
            self.lbl_camera.configure(image=ctk.CTkImage(img, size=(500,280)), text="")

    def check_ir(self):
        ir = self.hw.get_latest()['ir']
        if not self.recording and ir and not self.last_ir:
            self.start_detection()
        self.last_ir = ir
        self.after(100, self.check_ir)

    def start_detection(self):
        self.recording = True
        self.lbl_result.configure(text="🔄 ANALYZING...", text_color="#ff9500")
        threading.Thread(target=process_pipeline,
                         args=(self.model, self.picam2, self.hw, self,
                               self.update_gui_result, self.update_plot),
                         kwargs={"done_cb": lambda: setattr(self, "recording", False)},
                         daemon=True).start()

    def update_sensors(self):
        a, b = self.hw.get_bin_percentages()
        data = self.hw.get_latest()
        self.lbl_metal.configure(text="⚠️ DETECTED" if data['metal'] else "✅ SAFE",
                                 text_color="#ff3b30" if data['metal'] else "#34c759")
        self.lbl_gas.configure(text="⚠️ DANGER" if data['gas'] else "✅ CLEAN",
                               text_color="#ff3b30" if data['gas'] else "#0a84ff")
        self.lbl_ir.configure(text="OBJECT" if data['ir'] else "CLEAR",
                              text_color="#ff9500" if data['ir'] else "#34c759")
        self.lbl_bin_a.configure(text=f"{int(a)}%", text_color="#ff3b30" if a>80 else "#ff9500" if a>50 else "#34c759")
        self.lbl_bin_b.configure(text=f"{int(b)}%", text_color="#ff3b30" if b>80 else "#ff9500" if b>50 else "#34c759")
        self.after(500, self.update_sensors)

    def on_close(self):
        self.hw.cleanup()
        try: self.picam2.stop(); self.picam2.close()
        except: pass
        self.destroy()

if __name__ == "__main__":
    app = SmartWasteDashboard()
    app.protocol("WM_DELETE_WINDOW", app.on_close)
    app.mainloop()