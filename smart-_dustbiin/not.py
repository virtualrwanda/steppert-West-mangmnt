#!/usr/bin/env python3
import os
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path
import json
import customtkinter as ctk
from PIL import Image, ImageDraw, ImageFont
from ultralytics import YOLO

# ================================
# CONFIG
# ================================
MODEL_PATH = "best.pt"
VIDEO_FILE = "video.h264"
FRAME_DIR = "processed_frames"
PREVIEW_SIZE = (240, 135)
FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
OVERLAY_FONT_SIZE = 18
PROCESS_EVERY_N_FRAMES = 3
RECORD_DURATION_MS = 1000
CONFIG_FILE = "servo_config.json"

# GPIO PINS (Verify with your wiring!)
IR_OBSTACLE_PIN = 26
BUZZER_PIN = 16
LED_PIN = 18
GAS_SENSOR_PIN = 27
METAL_SENSOR_PIN = 17

SERVO1_PIN = 12  # Arm
SERVO2_PIN = 5   # Gate A/B
SERVO3_PIN = 6   # Gate C

BIN_TRIG_A, BIN_ECHO_A = 13, 19  # Metal
BIN_TRIG_B, BIN_ECHO_B = 26, 20  # Plastic
BIN_TRIG_C, BIN_ECHO_C = 21, 16  # Imyanda

# Bin Heights (cm) — Calibrate once
BIN_EMPTY = [58.98, 38.98, 45.0]
BIN_FULL  = [8.0,   8.0,   8.0]

# Servo Defaults
SERVO_CONFIG = {
    "CENTER_ANGLE": 123, "SERVO1_MAX": 198, "SERVO1_MIN": 2,
    "SERVO2_CENTER": 123, "SERVO2_MAX": 180, "SERVO2_MIN": 0,
    "SERVO3_CENTER": 90,  "SERVO3_MAX": 180, "SERVO3_MIN": 0
}

CATEGORIES = ["metal", "plastic", "imyanda"]
HAZARDOUS = ["battery", "chemical", "medical"]

os.makedirs(FRAME_DIR, exist_ok=True)
RECORD_CMD = ["libcamera-vid", "-t", str(RECORD_DURATION_MS), "--nopreview", "-o", VIDEO_FILE]

# ================================
# BRIGHT THEME
# ================================
THEME = {
    "bg": "#0A000F", "surface": "#1F0A2E", "primary": "#FF33AA", "glow": "#FF66CC",
    "success": "#00FFAA", "warning": "#FFDD00", "error": "#FF3366",
    "text": "#FFFFFF", "dim": "#FFCCEE",
    "bin_a": "#00FF88", "bin_b": "#00CCFF", "bin_c": "#FF66FF"
}
ctk.set_appearance_mode("dark")

# ================================
# GPIO
# ================================
import RPi.GPIO as GPIO
GPIO.setmode(GPIO.BCM)

# Inputs
for p in [IR_OBSTACLE_PIN, METAL_SENSOR_PIN, GAS_SENSOR_PIN,
          BIN_ECHO_A, BIN_ECHO_B, BIN_ECHO_C]:
    GPIO.setup(p, GPIO.IN, pull_up_down=GPIO.PUD_UP)

# Outputs
for p in [BUZZER_PIN, LED_PIN, BIN_TRIG_A, BIN_TRIG_B, BIN_TRIG_C,
          SERVO1_PIN, SERVO2_PIN, SERVO3_PIN]:
    GPIO.setup(p, GPIO.OUT); GPIO.output(p, GPIO.LOW)

servo1 = GPIO.PWM(SERVO1_PIN, 50); servo2 = GPIO.PWM(SERVO2_PIN, 50); servo3 = GPIO.PWM(SERVO3_PIN, 50)
for s in [servo1, servo2, servo3]: s.start(0)

# ================================
# CONFIG
# ================================
def load_config():
    global SERVO_CONFIG
    if os.path.exists(CONFIG_FILE):
        try: SERVO_CONFIG.update(json.load(open(CONFIG_FILE)))
        except: pass
load_config()

# ================================
# REAL-TIME SENSOR READINGS
# ================================
def measure(trig, echo):
    GPIO.output(trig, GPIO.HIGH); time.sleep(0.00001); GPIO.output(trig, GPIO.LOW)
    t1 = t2 = time.time()
    while GPIO.input(echo) == 0 and time.time()-t1 < 0.1: t1 = time.time()
    while GPIO.input(echo) == 1 and time.time()-t2 < 0.1: t2 = time.time()
    return max(0, (t2-t1)*34300/2)

def bin_level(idx):
    trig, echo = [BIN_TRIG_A, BIN_TRIG_B, BIN_TRIG_C][idx], [BIN_ECHO_A, BIN_ECHO_B, BIN_ECHO_C][idx]
    empty, full = BIN_EMPTY[idx], BIN_FULL[idx]
    d = measure(trig, echo)
    if d >= empty: return 0
    if d <= full: return 100
    return max(0, min(100, 100 * (1 - (d - full) / (empty - full))))

# Global sensor states
sensor_state = {
    "ir": False, "metal": False, "gas": False,
    "bins": [0, 0, 0], "hazard": False
}

def update_sensors():
    """REAL-TIME: Called every 100ms"""
    global sensor_state
    ir = GPIO.input(IR_OBSTACLE_PIN) == GPIO.LOW
    metal = GPIO.input(METAL_SENSOR_PIN) == GPIO.LOW
    gas = GPIO.input(GAS_SENSOR_PIN) == GPIO.HIGH
    bins = [bin_level(i) for i in range(3)]

    # Gas alert
    if gas and not sensor_state["hazard"]:
        GPIO.output(BUZZER_PIN, GPIO.HIGH); time.sleep(0.3); GPIO.output(BUZZER_PIN, GPIO.LOW)
        GPIO.output(LED_PIN, GPIO.HIGH)
        sensor_state["hazard"] = True
    elif not gas and sensor_state["hazard"]:
        GPIO.output(LED_PIN, GPIO.LOW)
        sensor_state["hazard"] = False

    # Full bin alert
    if any(b >= 95 for b in bins):
        GPIO.output(BUZZER_PIN, GPIO.HIGH); time.sleep(0.2); GPIO.output(BUZZER_PIN, GPIO.LOW)

    sensor_state.update({"ir": ir, "metal": metal, "gas": gas, "bins": bins})

# ================================
# SERVO
# ================================
def set_servo(servo, angle):
    duty = 2 + (angle/180)*10
    servo.ChangeDutyCycle(duty); time.sleep(0.3); servo.ChangeDutyCycle(0)

def reset_servos():
    set_servo(servo1, SERVO_CONFIG["CENTER_ANGLE"])
    set_servo(servo2, SERVO_CONFIG["SERVO2_CENTER"])
    set_servo(servo3, SERVO_CONFIG["SERVO3_CENTER"])

def sort_to_bin(cat):
    if cat == "metal":
        set_servo(servo1, SERVO_CONFIG["SERVO1_MAX"])
        time.sleep(1.5)
        set_servo(servo2, SERVO_CONFIG["SERVO2_MAX"])
    elif cat == "plastic":
        set_servo(servo1, SERVO_CONFIG["SERVO1_MIN"])
        time.sleep(1.5)
        set_servo(servo2, SERVO_CONFIG["SERVO2_MAX"])
    elif cat == "imyanda":
        set_servo(servo1, SERVO_CONFIG["CENTER_ANGLE"])
        time.sleep(1.5)
        set_servo(servo3, SERVO_CONFIG["SERVO3_MAX"])
    time.sleep(1)
    reset_servos()

# ================================
# GAUGE
# ================================
class Gauge(ctk.CTkCanvas):
    def __init__(self, parent, label, color):
        super().__init__(parent, width=58, height=72, highlightthickness=0, bg=THEME["surface"])
        self.create_text(29, 10, text=label, fill=THEME["dim"], font=("Arial", 7, "bold"))
        self.pct = self.create_text(29, 42, text="0%", fill=THEME["text"], font=("Arial", 11, "bold"))
        self.arc = self.create_arc(12, 24, 46, 58, start=0, extent=0, style="arc", outline=color, width=5)
        self.base_color = color
    def update(self, val):
        val = max(0, min(100, val))
        self.itemconfig(self.pct, text=f"{val:.0f}%")
        color = THEME["error"] if val >= 95 else THEME["warning"] if val >= 80 else self.base_color
        self.itemconfig(self.arc, outline=color)
        self.itemconfig(self.arc, extent=val * 1.8)

# ================================
# CALIBRATION
# ================================
class Calib(ctk.CTkToplevel):
    def __init__(self, parent):
        super().__init__(parent)
        self.title("CALIBRATE")
        self.geometry("420x500")
        self.configure(fg_color=THEME["bg"])

        ctk.CTkLabel(self, text="SERVO CALIBRATION", text_color=THEME["glow"], font=("Arial", 14, "bold")).pack(pady=10)

        def slider(frame, label, f, t, key, servo):
            row = ctk.CTkFrame(frame, fg_color="transparent"); row.pack(fill="x", padx=10, pady=2)
            ctk.CTkLabel(row, text=label, width=60, text_color=THEME["dim"]).pack(side="left")
            s = ctk.CTkSlider(row, from_=f, to=t, command=lambda v: [set_servo(servo, int(v)), lbl.configure(text=f"{int(v)}°")])
            s.set(SERVO_CONFIG[key]); s.pack(side="left", fill="x", expand=True, padx=5)
            lbl = ctk.CTkLabel(row, text=f"{SERVO_CONFIG[key]}°", width=40, text_color=THEME["primary"]); lbl.pack(side="right")

        f1 = ctk.CTkFrame(self, fg_color=THEME["surface"]); f1.pack(fill="x", padx=15, pady=5)
        ctk.CTkLabel(f1, text="SERVO 1 (ARM)", text_color=THEME["text"]).pack(anchor="w", padx=10, pady=3)
        slider(f1, "MIN", 0, 90, "SERVO1_MIN", servo1)
        slider(f1, "CENTER", 90, 150, "CENTER_ANGLE", servo1)
        slider(f1, "MAX", 150, 210, "SERVO1_MAX", servo1)

        f2 = ctk.CTkFrame(self, fg_color=THEME["surface"]); f2.pack(fill="x", padx=15, pady=5)
        ctk.CTkLabel(f2, text="SERVO 2 (GATE A/B)", text_color=THEME["text"]).pack(anchor="w", padx=10, pady=3)
        slider(f2, "CENTER", 90, 150, "SERVO2_CENTER", servo2)
        slider(f2, "MAX", 150, 210, "SERVO2_MAX", servo2)

        f3 = ctk.CTkFrame(self, fg_color=THEME["surface"]); f3.pack(fill="x", padx=15, pady=5)
        ctk.CTkLabel(f3, text="SERVO 3 (GATE C)", text_color=THEME["text"]).pack(anchor="w", padx=10, pady=3)
        slider(f3, "CENTER", 0, 180, "SERVO3_CENTER", servo3)
        slider(f3, "MAX", 0, 180, "SERVO3_MAX", servo3)

        btns = ctk.CTkFrame(self, fg_color="transparent"); btns.pack(pady=15)
        ctk.CTkButton(btns, text="RESET", fg_color=THEME["warning"], command=lambda: [set_servo(s, 90) for s in [servo1,servo2,servo3]]).pack(side="left", padx=5)
        ctk.CTkButton(btns, text="SAVE", fg_color=THEME["success"], command=lambda: [json.dump(SERVO_CONFIG, open(CONFIG_FILE,'w'), indent=2), parent.log("SAVED!")]).pack(side="left", padx=5)
        ctk.CTkButton(btns, text="CLOSE", fg_color=THEME["error"], command=self.destroy).pack(side="left", padx=5)

# ================================
# AI PROCESS
# ================================
def process_video(model, log, status, preview, sort_cb):
    global processing_active, waste_available_for_processing
    processing_active = True
    if not waste_available_for_processing: return log("CANCELLED")

    ts = datetime.now().strftime("%H%M%S")
    temp_dir = Path("tmp") / ts; temp_dir.mkdir(parents=True, exist_ok=True)
    subprocess.run(["ffmpeg", "-i", VIDEO_FILE, "-vf", f"fps=1/{PROCESS_EVERY_N_FRAMES}", str(temp_dir / "f%04d.jpg")], capture_output=True)

    frames = sorted(temp_dir.glob("f*.jpg"))
    if not frames: return log("NO FRAMES")

    results = {}; confs = {}; haz = False
    for i, f in enumerate(frames):
        if not waste_available_for_processing: break
        img = Image.open(f).convert("RGB")
        res = model.predict(img, conf=0.5, verbose=False)[0]
        name = res.names[res.probs.top1]
        conf = res.probs.top1conf.item()

        if name in HAZARDOUS: haz = True; log(f"HAZARD: {name}")
        if name in CATEGORIES: results[name] = results.get(name, 0) + 1; confs.setdefault(name, []).append(conf)

        if i == len(frames)-1:
            preview(ctk.CTkImage(light_image=add_overlay(img.copy(), name, conf), size=PREVIEW_SIZE))

    if waste_available_for_processing and results:
        dom = max(results.items(), key=lambda x: x[1])[0]
        avg_conf = sum(confs[dom]) / len(confs[dom])
        log(f"{dom.upper()} | {avg_conf:.0%}")
        sort_cb(dom, haz)
        status("SORTED", THEME["success"])
    else:
        log("NO MATCH")
    processing_active = False
    import shutil; shutil.rmtree(temp_dir)

def add_overlay(img, label, conf):
    draw = ImageDraw.Draw(img)
    font = ImageFont.truetype(FONT_PATH, OVERLAY_FONT_SIZE) if os.path.exists(FONT_PATH) else ImageFont.load_default()
    text = f"{label} {conf:.0%}"
    w = draw.textlength(text, font=font)
    draw.rectangle([img.width-w-14, 6, img.width-4, 26], fill=(255,51,170,220))
    draw.text((img.width-w-10, 8), text, font=font, fill=(255,255,255))
    return img

# ================================
# MAIN APP
# ================================
class App(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("REAL-TIME SORTER")
        self.geometry("800x480")
        self.configure(fg_color=THEME["bg"])
        global app; app = self

        self.model = YOLO(MODEL_PATH)
        self.last_ir = False

        self.build_ui()
        reset_servos()
        self.after(100, self.realtime_loop)  # Start real-time loop

    def build_ui(self):
        hdr = ctk.CTkFrame(self, fg_color=THEME["surface"], height=36)
        hdr.pack(fill="x"); hdr.pack_propagate(False)
        ctk.CTkLabel(hdr, text="REAL-TIME WASTE SORTER", text_color=THEME["glow"], font=("Arial", 14, "bold")).pack(side="left", padx=12, pady=8)
        self.status = ctk.CTkLabel(hdr, text="READY", text_color=THEME["success"], font=("Arial", 10, "bold"))
        self.status.pack(side="right", padx=12, pady=8)

        main = ctk.CTkFrame(self, fg_color="transparent")
        main.pack(fill="both", expand=True, padx=6, pady=4)

        left = ctk.CTkFrame(main, fg_color=THEME["surface"], width=380)
        left.pack(side="left", fill="both", expand=True, padx=(0,4)); left.pack_propagate(False)

        prev = ctk.CTkFrame(left, height=145, fg_color="#2A0F3A")
        prev.pack(fill="x", pady=(0,4)); prev.pack_propagate(False)
        self.prev_lbl = ctk.CTkLabel(prev, text="PREVIEW", width=PREVIEW_SIZE[0], height=PREVIEW_SIZE[1], fg_color="#1A0A2A", corner_radius=6)
        self.prev_lbl.pack(pady=6)

        ctrl = ctk.CTkFrame(left, height=32)
        ctrl.pack(fill="x", pady=(0,4)); ctrl.pack_propagate(False)
        self.btn_rec = ctk.CTkButton(ctrl, text="REC", width=70, fg_color=THEME["primary"], command=self.start_rec)
        self.btn_rec.pack(side="left", padx=4)
        self.btn_stop = ctk.CTkButton(ctrl, text="STOP", width=70, fg_color=THEME["error"], command=self.stop, state="disabled")
        self.btn_stop.pack(side="left", padx=4)
        ctk.CTkButton(ctrl, text="CALIB", width=80, fg_color=THEME["glow"], command=lambda: Calib(self)).pack(side="left", padx=4)

        res = ctk.CTkFrame(left, height=50, fg_color="#2A0F3A")
        res.pack(fill="x"); res.pack_propagate(False)
        self.res_lbl = ctk.CTkLabel(res, text="Awaiting...", text_color=THEME["dim"], font=("Arial", 11))
        self.res_lbl.pack(pady=8)

        right = ctk.CTkFrame(main, fg_color=THEME["surface"], width=400)
        right.pack(side="right", fill="both", expand=True, padx=(4,0)); right.pack_propagate(False)

        gauge_row = ctk.CTkFrame(right, height=80, fg_color="#2A0F3A")
        gauge_row.pack(fill="x", pady=(0,4)); gauge_row.pack_propagate(False)
        self.gauges = [
            Gauge(gauge_row, "METAL", THEME["bin_a"]),
            Gauge(gauge_row, "PLASTIC", THEME["bin_b"]),
            Gauge(gauge_row, "IMYANDA", THEME["bin_c"])
        ]
        for g in self.gauges: g.pack(side="left", padx=12, pady=5)

        sensors = ctk.CTkFrame(right, height=60, fg_color="#2A0F3A")
        sensors.pack(fill="x", pady=(0,4)); sensors.pack_propagate(False)
        self.ir_lbl = ctk.CTkLabel(sensors, text="IR: CLEAR", text_color=THEME["success"], font=("Arial", 9))
        self.ir_lbl.pack(side="left", padx=10, pady=6)
        self.metal_lbl = ctk.CTkLabel(sensors, text="METAL: NO", text_color=THEME["dim"], font=("Arial", 9))
        self.metal_lbl.pack(side="left", padx=10, pady=6)
        self.gas_lbl = ctk.CTkLabel(sensors, text="GAS: SAFE", text_color=THEME["success"], font=("Arial", 9))
        self.gas_lbl.pack(side="right", padx=10, pady=6)

        log = ctk.CTkFrame(right, fg_color="#2A0F3A")
        log.pack(fill="both", expand=True)
        self.log_box = ctk.CTkTextbox(log, font=("Courier", 8), fg_color="#1A0A2A", text_color=THEME["dim"])
        self.log_box.pack(fill="both", expand=True, padx=6, pady=6)
        self.log("REAL-TIME SENSORS ACTIVE")

    def log(self, msg):
        def _(): 
            self.log_box.configure(state="normal")
            self.log_box.insert("end", f"[{datetime.now().strftime('%H:%M:%S')}] {msg}\n")
            self.log_box.see("end")
            self.log_box.configure(state="disabled")
        self.after(0, _)

    def realtime_loop(self):
        """REAL-TIME UPDATE LOOP — 100ms"""
        update_sensors()
        s = sensor_state

        # Update UI
        self.ir_lbl.configure(text="IR: WASTE" if s["ir"] else "IR: CLEAR", text_color=THEME["primary"] if s["ir"] else THEME["success"])
        self.metal_lbl.configure(text="METAL: YES" if s["metal"] else "METAL: NO", text_color=THEME["primary"] if s["metal"] else THEME["dim"])
        self.gas_lbl.configure(text="GAS: HAZARD" if s["gas"] else "GAS: SAFE", text_color=THEME["error"] if s["gas"] else THEME["success"])
        for i, g in enumerate(self.gauges): g.update(s["bins"][i])

        # Auto-record on waste
        if s["ir"] and not self.last_ir and not recording_active and not processing_active:
            self.log("WASTE DETECTED → RECORDING")
            self.start_rec()
        self.last_ir = s["ir"]

        self.after(100, self.realtime_loop)  # 100ms loop

    def start_rec(self):
        global recording_active, current_record_process
        if recording_active: return
        recording_active = True
        self.btn_rec.configure(state="disabled"); self.btn_stop.configure(state="normal")
        self.status.configure(text="RECORDING...", text_color=THEME["primary"])
        self.log("CAPTURING...")
        current_record_process = subprocess.Popen(RECORD_CMD)
        self.after(RECORD_DURATION_MS + 800, self.finish_rec)

    def finish_rec(self):
        global recording_active, processing_active
        if current_record_process: current_record_process.terminate()
        recording_active = False
        if sensor_state["ir"]:
            self.status.configure(text="AI...", text_color=THEME["warning"])
            self.log("ANALYZING...")
            threading.Thread(target=process_video, args=(self.model, self.log, self.set_status, self.show_prev, self.sort), daemon=True).start()
        else:
            self.set_status("READY", THEME["success"])
        self.btn_rec.configure(state="normal"); self.btn_stop.configure(state="disabled")

    def stop(self):
        global current_record_process, recording_active, processing_active
        if current_record_process: current_record_process.kill()
        recording_active = processing_active = False
        self.log("STOPPED"); self.set_status("READY", THEME["success"])
        self.btn_rec.configure(state="normal"); self.btn_stop.configure(state="disabled")

    def set_status(self, txt, col): self.after(0, lambda: self.status.configure(text=txt, text_color=col))
    def show_prev(self, img): self.after(0, lambda: self.prev_lbl.configure(image=img, text=""))
    def sort(self, cat, haz):
        if sensor_state["ir"]:
            h = " HAZARD" if haz else ""
            self.res_lbl.configure(text=f"{cat.upper()}{h}", text_color=THEME["error"] if haz else THEME["primary"])
            sort_to_bin(cat)
            self.log(f"SORTED → {cat.upper()}")
            self.set_status("READY", THEME["success"])
        else:
            self.log("CANCELLED")

# ================================
# RUN
# ================================
if __name__ == "__main__":
    try: subprocess.run(["ffmpeg", "-version"], capture_output=True, check=True)
    except: os.system("sudo apt update && sudo apt install ffmpeg -y")
    try:
        app = App()
        app.mainloop()
    finally:
        [s.stop() for s in [servo1, servo2, servo3]]
        GPIO.cleanup()