r"""
ESP32-CAM (OV3660) -> Hybrid AI (YOLOv8 + GTSRB Close-Up ViT) -> ESP32-C3 1.44" TFT Display
- Stage 1: YOLOv8 detects signs at normal/road distance (with bounding boxes)
- Stage 2: GTSRB ViT (bazyl/gtsrb-model, 44 classes incl. 'None') catches close-up signs filling the frame!

Run:
  py -3.13 "C:\Users\Setha\OneDrive\Documents\Arduino\CameraWebServer\esp32_cam_sign_bridge.py"

Keys:
  v/s/x/h/u/f : Switch resolution (VGA / SVGA / XGA / 720p / UXGA / 1080p)
  1-9         : Manually test signs on the ESP32-C3 display
  0           : Clear display back to AI READY
  q / ESC     : Quit
"""

import json
import threading
import time
import urllib.request
import numpy as np
import cv2
import torch
import websocket
from PIL import Image
from huggingface_hub import hf_hub_download
from transformers import AutoImageProcessor, AutoModelForImageClassification
from ultralytics import YOLO

CAM_IP = "172.20.10.6"          # ESP32-CAM IP
C3_IP  = "172.20.10.3"          # ESP32-C3 TFT + L298N Motor Controller IP
ROSBRIDGE_URL = "ws://localhost:9090"  # ROS 2 Jazzy rosbridge WebSocket in WSL
YOLO_CONF      = 0.45    # Minimum YOLOv8 confidence
CLOSEUP_CONF   = 0.92    # High threshold so room background never falsely triggers
STABLE_FRAMES  = 1       # Instant reaction once confidence threshold is met
YOLO_IMGSZ     = 416
MANUAL_HOLD_S  = 5.0     # Pressing 1-9/0 pauses AI auto-override for 5 seconds

STREAM_URL = f"http://{CAM_IP}:81/stream"

# Stage 1: YOLOv8 class name -> ESP32-C3 sign command
YOLO_TO_SIGN = {
    "Stop": "stop",
    "Speed Limit 20": "speed20",
    "Speed Limit 30": "speed30",
    "Speed Limit 50": "speed50",
    "Speed Limit 60": "speed60",
    "Speed Limit 70": "speed70",
    "Speed Limit 80": "speed80",
    "Speed Limit 100": "speed100",
    "Speed Limit 120": "speed120",
    "No Entry": "no_entry",
    "Turn Left": "left",
    "Go Left or Straight": "left",
    "Turn Right": "right",
    "Go Right or Straight": "right",
    "Go Straight": "straight",
    "End of Right Road -Go straight-": "straight",
    "Give Way": "yield",
    "Danger Ahead": "warning",
    "Road Work": "warning",
    "Slippery Road": "warning",
    "Snow Warning Sign": "warning",
    "Pedestrian": "warning",
    "Deer Zone": "warning",
    "Left Curve Ahead": "warning",
    "Left Sharp Curve": "warning",
    "Right Curve Ahead": "warning",
    "Right Sharp Curve": "warning",
    "Traffic Signals Ahead": "warning",
    "Huddle Road": "warning",
}

# Stage 2: bazyl/gtsrb-model (44 classes) -> ESP32-C3 sign command
GTSRB_TO_SIGN = {
    "Stop": "stop",
    "Speed limit (20km/h)": "speed20",
    "Speed limit (30km/h)": "speed30",
    "Speed limit (50km/h)": "speed50",
    "Speed limit (60km/h)": "speed60",
    "Speed limit (70km/h)": "speed70",
    "Speed limit (80km/h)": "speed80",
    "Speed limit (100km/h)": "speed100",
    "Speed limit (120km/h)": "speed120",
    "No entry": "no_entry",
    "Turn left ahead": "left",
    "Go straight or left": "left",
    "Keep left": "left",
    "Turn right ahead": "right",
    "Go straight or right": "right",
    "Keep right": "right",
    "Ahead only": "straight",
    "Yield": "yield",
    "General caution": "warning",
    "Dangerous curve left": "warning",
    "Dangerous curve right": "warning",
    "Double curve": "warning",
    "Bumpy road": "warning",
    "Slippery road": "warning",
    "Road narrows on the right": "warning",
    "Road work": "warning",
    "Traffic signals": "warning",
    "Pedestrians": "warning",
    "Children crossing": "warning",
    "Bicycles crossing": "warning",
    "Beware of ice/snow": "warning",
    "Wild animals crossing": "warning",
}

KEY_SIGNS = {
    ord("1"): "stop",
    ord("2"): "speed50",
    ord("3"): "speed80",
    ord("4"): "no_entry",
    ord("5"): "left",
    ord("6"): "right",
    ord("7"): "straight",
    ord("8"): "warning",
    ord("9"): "yield",
    ord("0"): "clear",
}

RES_KEYS = {
    ord("v"): ("VGA 640x480", 10),
    ord("s"): ("SVGA 800x600", 11),
    ord("x"): ("XGA 1024x768", 12),
    ord("h"): ("HD 1280x720", 13),
    ord("u"): ("UXGA 1600x1200", 15),
    ord("f"): ("FHD 1920x1080", 16),
}

# Shared state across threads
state_lock = threading.Lock()
latest_frame = None
latest_frame_id = 0
latest_boxes = []        # (x1, y1, x2, y2, label_name, conf, is_mapped)
closeup_label = ""       # Shown when Stage 2 GTSRB classifier triggers
cam_fps = 0.0
ai_fps = 0.0
last_sent_sign = None
ai_enabled = True        # Toggle with 'm' key
manual_hold_until = 0.0  # Pause AI auto-send briefly after manual keypress
ros_connected = False
running = True


def set_cam_control(var: str, val: int) -> None:
    try:
        urllib.request.urlopen(f"http://{CAM_IP}/control?var={var}&val={val}", timeout=2).read()
    except Exception as e:
        print(f"[CAM] Could not set {var}={val}: {e}")


manual_aec = 110


def configure_camera() -> None:
    """Lock manual shutter (LED OFF to prevent brownouts/reboots) so TFT never overexposes."""
    for var, val in [
        ("framesize", 11),
        ("quality", 12),
        ("aec", 0),
        ("aec_value", manual_aec),
        ("agc", 0),
        ("agc_gain", 0),
        ("brightness", -1),
        ("contrast", 1),
        ("led_intensity", 0),
    ]:
        set_cam_control(var, val)


_ros_ws = None
_ros_lock = threading.Lock()


def _ensure_rosbridge():
    """Connect to ROS 2 Jazzy rosbridge_server on ws://localhost:9090 if running."""
    global _ros_ws, ros_connected
    if _ros_ws is not None:
        return _ros_ws
    try:
        ws = websocket.create_connection(ROSBRIDGE_URL, timeout=1.5)
        ws.send(json.dumps({"op": "advertise", "topic": "/traffic_sign", "type": "std_msgs/msg/String"}))
        ws.send(json.dumps({"op": "advertise", "topic": "/cmd_vel", "type": "geometry_msgs/msg/Twist"}))
        _ros_ws = ws
        ros_connected = True
        print(f"[ROS 2] Connected to rosbridge at {ROSBRIDGE_URL}")
    except Exception:
        _ros_ws = None
        ros_connected = False
    return _ros_ws


def _sign_to_twist(sign_name: str) -> dict:
    lin_x, ang_z = 0.0, 0.0
    if sign_name == "straight" or sign_name.startswith("speed"):
        lin_x = 0.5
    elif sign_name == "backward":
        lin_x = -0.5
    elif sign_name == "left":
        ang_z = 0.8
    elif sign_name == "right":
        ang_z = -0.8
    return {
        "linear": {"x": lin_x, "y": 0.0, "z": 0.0},
        "angular": {"x": 0.0, "y": 0.0, "z": ang_z},
    }


def send_sign_async(sign_name: str, force: bool = False) -> None:
    global last_sent_sign, _ros_ws, ros_connected
    if not force and sign_name == last_sent_sign:
        return
    last_sent_sign = sign_name

    def _worker():
        global _ros_ws, ros_connected
        published_ros = False
        with _ros_lock:
            ws = _ensure_rosbridge()
            if ws is not None:
                try:
                    ws.send(json.dumps({
                        "op": "publish",
                        "topic": "/traffic_sign",
                        "msg": {"data": sign_name},
                    }))
                    ws.send(json.dumps({
                        "op": "publish",
                        "topic": "/cmd_vel",
                        "msg": _sign_to_twist(sign_name),
                    }))
                    published_ros = True
                    print(f"[ROS 2] Published /traffic_sign='{sign_name}' & /cmd_vel")
                except Exception as e:
                    print(f"[ROS 2] Publish error ({e}), reconnecting next...")
                    try:
                        ws.close()
                    except Exception:
                        pass
                    _ros_ws = None
                    ros_connected = False

        if not published_ros:
            url = f"http://{C3_IP}/sign?name={sign_name}"
            try:
                urllib.request.urlopen(url, timeout=1.5).read()
                print(f"[C3 Direct] -> {sign_name}")
            except Exception as e:
                print(f"[C3 Direct] Error sending '{sign_name}': {e}")

    threading.Thread(target=_worker, daemon=True).start()


def sharpen_frame(frame: np.ndarray) -> np.ndarray:
    blur = cv2.GaussianBlur(frame, (0, 0), 1.5)
    return cv2.addWeighted(frame, 1.5, blur, -0.5, 0)


def camera_thread() -> None:
    """Fast, zero-stall pure-Python MJPEG reader (re-applies exposure on every reconnect)."""
    global latest_frame, latest_frame_id, cam_fps
    while running:
        try:
            configure_camera()
            resp = urllib.request.urlopen(STREAM_URL, timeout=4)
            buf = bytearray()
            count = 0
            t0 = time.time()

            while running:
                chunk = resp.read(4096)
                if not chunk:
                    break
                buf.extend(chunk)

                end = buf.rfind(b"\xff\xd9")
                if end != -1:
                    start = buf.rfind(b"\xff\xd8", 0, end)
                    if start != -1:
                        jpg = bytes(buf[start : end + 2])
                        del buf[: end + 2]
                        frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                        if frame is not None:
                            with state_lock:
                                latest_frame = frame
                                latest_frame_id += 1
                            count += 1
                            dt = time.time() - t0
                            if dt >= 1.0:
                                cam_fps = count / dt
                                count = 0
                                t0 = time.time()
                    else:
                        del buf[: end + 2]

                if len(buf) > 1_000_000:
                    buf.clear()

            resp.close()
        except Exception as e:
            print(f"[CAM] Reconnecting ({e})...")
            time.sleep(0.5)


def ai_thread(yolo_model: YOLO, gtsrb_proc, gtsrb_model) -> None:
    """Hybrid AI: runs YOLOv8 first, falls back to GTSRB ViT for close-up signs."""
    global latest_boxes, closeup_label, ai_fps
    candidate = None
    streak = 0
    count = 0
    t0 = time.time()
    last_processed_id = -1

    while running:
        with state_lock:
            if latest_frame is None or latest_frame_id == last_processed_id:
                frame = None
            else:
                frame = latest_frame.copy()
                last_processed_id = latest_frame_id
        if frame is None:
            time.sleep(0.02)
            continue

        # Stage 1: YOLOv8 object detection (normal/far distance)
        results = yolo_model.predict(frame, conf=YOLO_CONF, imgsz=YOLO_IMGSZ, verbose=False)
        boxes_out = []
        best_sign = None
        best_conf = 0.0

        for box in results[0].boxes:
            cls_id = int(box.cls[0])
            conf = float(box.conf[0])
            label_name = yolo_model.names[cls_id]
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            mapped = YOLO_TO_SIGN.get(label_name)
            boxes_out.append((x1, y1, x2, y2, label_name, conf, mapped is not None))
            if mapped and conf > best_conf:
                best_conf = conf
                best_sign = mapped

        # Stage 2: GTSRB ViT close-up fallback (when YOLO finds no mapped sign)
        cu_text = ""
        if best_sign is None:
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            pil_img = Image.fromarray(rgb)
            inp = gtsrb_proc(images=pil_img, return_tensors="pt")
            with torch.no_grad():
                probs = torch.softmax(gtsrb_model(**inp).logits[0], dim=-1)
            conf_val, idx = torch.max(probs, dim=-1)
            conf_f = float(conf_val)
            raw_label = gtsrb_model.config.id2label[int(idx)]
            mapped_cu = GTSRB_TO_SIGN.get(raw_label)
            if mapped_cu and conf_f >= CLOSEUP_CONF:
                best_sign = mapped_cu
                cu_text = f"CLOSE-UP: {raw_label} ({conf_f:.0%})"

        with state_lock:
            latest_boxes = boxes_out
            closeup_label = cu_text

        if best_sign is not None and ai_enabled and time.time() >= manual_hold_until:
            if best_sign == candidate:
                streak += 1
            else:
                candidate = best_sign
                streak = 1
            if streak >= STABLE_FRAMES:
                send_sign_async(best_sign)
        else:
            streak = 0

        count += 1
        dt = time.time() - t0
        if dt >= 1.0:
            ai_fps = count / dt
            count = 0
            t0 = time.time()


def main() -> None:
    global running, ai_enabled, manual_hold_until, manual_aec
    print("Loading Stage 1: YOLOv8 (ankitjha07/Traffic-Sign-Detection-YOLOv8)...")
    yolo_path = hf_hub_download(
        repo_id="ankitjha07/Traffic-Sign-Detection-YOLOv8",
        filename="best.pt",
    )
    yolo_model = YOLO(yolo_path)

    print("Loading Stage 2: Close-Up GTSRB ViT (bazyl/gtsrb-model)...")
    gtsrb_proc = AutoImageProcessor.from_pretrained("bazyl/gtsrb-model")
    gtsrb_model = AutoModelForImageClassification.from_pretrained("bazyl/gtsrb-model")
    gtsrb_model.eval()
    print("Hybrid AI ready!")

    configure_camera()
    _ensure_rosbridge()
    print(f"Camera stream : {STREAM_URL} (SVGA 800x600 4:3, Q=12)")
    print(f"C3 display IP : http://{C3_IP}")
    print(f"ROS 2 Bridge  : {'CONNECTED' if ros_connected else 'OFFLINE (direct HTTP fallback)'}")
    print("Keys: [m] Toggle AI Auto | [1-9] manual drive | [0] stop/clear | [v/s/x/h/u/f] res | [q] quit")

    threading.Thread(target=camera_thread, daemon=True).start()
    threading.Thread(target=ai_thread, args=(yolo_model, gtsrb_proc, gtsrb_model), daemon=True).start()

    win_name = "ESP32-CAM -> Hybrid AI (YOLO + GTSRB) -> C3 Display"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    try:
        while True:
            with state_lock:
                frame = None if latest_frame is None else latest_frame.copy()
                boxes = list(latest_boxes)
                cu_text = closeup_label

            if frame is not None:
                frame = sharpen_frame(frame)
                for x1, y1, x2, y2, label_name, conf, is_mapped in boxes:
                    color = (0, 255, 0) if is_mapped else (0, 165, 255)
                    cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
                    cv2.putText(
                        frame,
                        f"{label_name} {conf:.0%}",
                        (x1, max(25, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        color,
                        2,
                    )

                ros_tag = "ROS2" if ros_connected else "DIRECT"
                ai_tag = "ON" if (ai_enabled and time.time() >= manual_hold_until) else "PAUSED"
                hud = f"Cam:{cam_fps:.1f} | AI:{ai_tag} | {ros_tag} | C3:{last_sent_sign or 'idle'}"
                cv2.putText(frame, hud, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

                if cu_text:
                    h = frame.shape[0]
                    cv2.putText(frame, cu_text, (12, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 255, 0), 2)

                cv2.imshow(win_name, frame)

            key = cv2.waitKey(20) & 0xFF
            if key in (27, ord("q")):
                break
            elif key == ord("b"):
                manual_hold_until = time.time() + MANUAL_HOLD_S
                send_sign_async("backward", force=True)
            elif key == ord("m"):
                ai_enabled = not ai_enabled
                print(f"[AI] Auto-detection {'ENABLED' if ai_enabled else 'PAUSED (manual mode)'}")
            elif key in KEY_SIGNS:
                # Keys 1-9/0 change ONLY the 1.44" TFT sign simulator (so camera + AI + ROS 2 drive the motors!)
                sign_to_show = KEY_SIGNS[key]
                def _show_tft(s=sign_to_show):
                    try:
                        urllib.request.urlopen(f"http://{C3_IP}/sign?name={s}", timeout=1.5).read()
                        print(f"[TFT Simulator] Displaying '{s}' for camera to recognize...")
                    except Exception as e:
                        print(f"[TFT Simulator] Error: {e}")
                threading.Thread(target=_show_tft, daemon=True).start()
            elif key == ord("["):
                manual_aec = max(10, manual_aec - 20)
                set_cam_control("aec_value", manual_aec)
                print(f"[CAM] Exposure darker -> aec_value={manual_aec}")
            elif key == ord("]"):
                manual_aec = min(400, manual_aec + 20)
                set_cam_control("aec_value", manual_aec)
                print(f"[CAM] Exposure brighter -> aec_value={manual_aec}")
            elif key in RES_KEYS:
                rname, rcode = RES_KEYS[key]
                print(f"[CAM] Switching resolution -> {rname}")
                set_cam_control("framesize", rcode)
    finally:
        running = False
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
