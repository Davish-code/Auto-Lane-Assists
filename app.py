from flask import Flask, render_template, Response, jsonify
import cv2
import numpy as np
import mediapipe as mp
import time
import math
import threading
import socket
from ultralytics import YOLO

app = Flask(__name__)

# ============================================================
#  1. WIRELESS HARDWARE CONFIGURATION (UDP)
# ============================================================
# CHANGE THIS IP to the one printed in your Arduino Serial Monitor
ESP32_IP = "192.168.137.60"
UDP_PORT = 4210
udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

# ============================================================
#  2. ROAD & CAR GEOMETRY (Physical measurements in cm)
# ============================================================
LANE_WIDTH_CM       = 25.0       # Each lane width
EDGE_LINE_CM        = 3.0        # Solid white edge line width
FULL_LANE_CM        = LANE_WIDTH_CM + EDGE_LINE_CM   # 28 cm per lane
ROAD_WIDTH_CM       = 2 * FULL_LANE_CM               # 56 cm total road
ROAD_LENGTH_CM      = 120.0      # 1.2 m track length
DASHED_LINE_CM      = 3.0        # Center dashed line width

CAR_LENGTH_CM       = 20.0       # Car body length
CAR_WIDTH_CM        = 15.0       # Car body breadth
WHEELBASE_CM        = 15.0       # Rear-to-front wheel center distance
CAM_OFFSET_CM       = CAR_WIDTH_CM / 2.0  # 7.5 cm from each edge

# ============================================================
#  3. GLOBAL SHARED MEMORY (Thread-Safe)
# ============================================================
current_system_state    = "NORMAL"
target_hardware_state   = "R"
current_ear             = 0.35
turn_direction          = "CENTER_LANE"
simulated_speed         = 80
EYE_CLOSED_THRESHOLD    = 0.22

# Road AI Globals
obstacle_detected       = False
shoulder_reached        = False
safe_pullover_direction = "LEFT"
current_lane_offset     = 0.0       # pixels: +ve = car right of center
lane_confidence         = 0.0       # 0-1 confidence in lane detection
maneuver_substage       = "NONE"    # NONE / SHIFT / STRAIGHTEN / COAST / PARKED

# FSM Dynamic Timing
maneuver_stage          = 0
alignment_start_time    = 0

# Frame buffers for MJPEG stream routes
latest_driver_jpeg      = None
latest_road_jpeg        = None

# Lock for thread-safe access to shared vision data
vision_lock = threading.Lock()

# Load YOLOv8 Nano weights once at startup
print("[SYSTEM] Loading YOLOv8 Object Detection Engine...")
yolo_model = YOLO("yolov8n.pt")

# ============================================================
#  4. DEDICATED UDP WORKER THREAD
# ============================================================
def udp_worker():
    global target_hardware_state
    print(f"[SYSTEM] UDP Thread Active. Targeting ESP32 at {ESP32_IP}:{UDP_PORT}")
    while True:
        try:
            udp_socket.sendto(target_hardware_state.encode(), (ESP32_IP, UDP_PORT))
        except Exception:
            pass
        time.sleep(0.03)  # ~30 Hz

# ============================================================
#  5. LANE DETECTION ENGINE (Closed-Loop Vision)
# ============================================================

def get_perspective_transform(w, h):
    """
    Build a bird's-eye perspective transform matrix.
    Source trapezoid is from the camera's POV (wider at bottom, narrower at top).
    Destination is a top-down rectangle.
    
    Calibrated for the car-mounted camera centered on a 56cm-wide road:
    - Camera sees ~40-50cm width at the bottom of the frame
    - The road narrows towards the top due to perspective
    """
    # Source points: trapezoid in the original camera frame
    # These capture the road surface from the bottom 60% ROI
    src = np.float32([
        [int(w * 0.10), h],          # bottom-left
        [int(w * 0.90), h],          # bottom-right
        [int(w * 0.40), int(h * 0.0)],  # top-left
        [int(w * 0.60), int(h * 0.0)],  # top-right
    ])
    
    # Destination: rectangle for bird's-eye view
    dst = np.float32([
        [int(w * 0.20), h],
        [int(w * 0.80), h],
        [int(w * 0.20), 0],
        [int(w * 0.80), 0],
    ])
    
    M = cv2.getPerspectiveTransform(src, dst)
    M_inv = cv2.getPerspectiveTransform(dst, src)
    return M, M_inv, src, dst


def classify_lane_lines(contours, frame_w, frame_h):
    """
    Classify detected white contours into:
    - 'solid': Tall continuous edge lines (aspect ratio > 3.0)
    - 'dashed': Shorter segments near center (aspect ratio 0.5 - 3.0)
    
    Returns:
        solid_lines:  list of (x_center, contour) for solid edge lines
        dashed_lines: list of (x_center, contour) for dashed center segments
    """
    solid_lines = []
    dashed_lines = []
    
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < 150:  # Skip noise
            continue
        
        x, y, bw, bh = cv2.boundingRect(cnt)
        
        if bw == 0:
            continue
            
        aspect_ratio = float(bh) / float(bw)
        x_center = x + bw // 2
        
        # Solid edge lines: tall and narrow (continuous vertical strips)
        # They appear at the extreme left and right of the road
        if aspect_ratio > 3.0 and bh > frame_h * 0.25:
            solid_lines.append((x_center, cnt, x, y, bw, bh))
        
        # Dashed center line segments: roughly square or slightly tall
        # They appear near the horizontal center of the frame
        elif area > 200 and 0.3 < aspect_ratio < 4.0:
            dashed_lines.append((x_center, cnt, x, y, bw, bh))
    
    return solid_lines, dashed_lines


def compute_lane_position(solid_lines, dashed_lines, frame_w, frame_h):
    """
    Determine:
    1. Which lane the car is in (LEFT or RIGHT)
    2. The lateral offset from lane center
    3. The safe pullover direction (away from dashed line, towards nearest solid edge)
    4. Whether the shoulder (solid edge) has been reached
    
    Camera is at the center of the car (7.5cm from each side).
    Road: |3cm solid|25cm lane|3cm dashed|25cm lane|3cm solid|
    Total = 59cm, but we treat each lane+edge as 28cm
    
    Strategy:
    - Find the dashed center line X position → road center
    - Compare to frame center → determines which lane we're in
    - Pullover direction = AWAY from dashed line (towards nearest solid edge)
    """
    cam_center_x = frame_w // 2
    
    pullover_dir = "LEFT"   # default
    lateral_offset = 0.0
    at_shoulder = False
    confidence = 0.0
    
    # --- Method 1: Use dashed line centroid as road center reference ---
    if dashed_lines:
        dashed_x_positions = [d[0] for d in dashed_lines]
        dashed_center_x = int(np.mean(dashed_x_positions))
        
        # Lateral offset: positive = camera (car) is RIGHT of the dashed center
        lateral_offset = cam_center_x - dashed_center_x
        
        # If dashed line is to the LEFT of camera → car is in RIGHT lane → pull RIGHT
        # If dashed line is to the RIGHT of camera → car is in LEFT lane → pull LEFT
        # Rule: Move AWAY from dashed line (towards nearest solid edge)
        if lateral_offset > 0:
            # Car is to the right of dashed center → car is in RIGHT lane
            # Nearest solid edge is to the RIGHT → pull RIGHT
            pullover_dir = "RIGHT"
        else:
            # Car is to the left of dashed center → car is in LEFT lane
            # Nearest solid edge is to the LEFT → pull LEFT
            pullover_dir = "LEFT"
        
        confidence = min(1.0, len(dashed_lines) / 3.0)  # More segments = higher confidence
    
    # --- Method 2: Fallback using solid lines if dashed detection fails ---
    elif solid_lines:
        solid_x_positions = [s[0] for s in solid_lines]
        
        left_solids = [x for x in solid_x_positions if x < cam_center_x]
        right_solids = [x for x in solid_x_positions if x >= cam_center_x]
        
        if left_solids and right_solids:
            # Both edges visible — car is roughly centered
            left_edge_x = max(left_solids)
            right_edge_x = min(right_solids)
            road_center = (left_edge_x + right_edge_x) // 2
            lateral_offset = cam_center_x - road_center
            
            if lateral_offset > 0:
                pullover_dir = "RIGHT"
            else:
                pullover_dir = "LEFT"
        elif left_solids:
            # Only left edge visible → car might be near left edge already
            pullover_dir = "LEFT"
            lateral_offset = -(cam_center_x - max(left_solids))
        elif right_solids:
            pullover_dir = "RIGHT"
            lateral_offset = min(right_solids) - cam_center_x
        
        confidence = 0.6
    
    # --- Shoulder-reached detection ---
    # When the nearest solid edge line is close to the center of the frame,
    # it means the car has moved close enough to the shoulder
    if solid_lines:
        if pullover_dir == "LEFT":
            left_solids = [s for s in solid_lines if s[0] < cam_center_x]
            if left_solids:
                nearest_edge_x = max(s[0] for s in left_solids)
                # The solid line should be roughly where the car's left side is
                # Camera is 7.5cm from left edge. In a 25cm lane, the solid line
                # is 25cm from center. When car reaches edge, solid line appears
                # at about 30-40% from left of frame
                edge_proximity = nearest_edge_x / float(frame_w)
                if edge_proximity > 0.32:
                    at_shoulder = True
        else:
            right_solids = [s for s in solid_lines if s[0] >= cam_center_x]
            if right_solids:
                nearest_edge_x = min(s[0] for s in right_solids)
                edge_proximity = nearest_edge_x / float(frame_w)
                if edge_proximity < 0.68:
                    at_shoulder = True
    
    return pullover_dir, lateral_offset, at_shoulder, confidence


# ============================================================
#  6. ROAD VISION WORKER (Lane Detection + YOLOv8)
# ============================================================
def road_vision_worker():
    global latest_road_jpeg, obstacle_detected, shoulder_reached
    global safe_pullover_direction, current_lane_offset, lane_confidence
    
    print("[SYSTEM] Road Vision & Lane Detection Engine Initialized.")
    cap_road = cv2.VideoCapture(0, cv2.CAP_DSHOW)  # 0 = USB Camera on car
    
    # Allow camera to warm up
    time.sleep(1.0)
    
    # Perspective transform matrices (computed once after first frame)
    M = None
    M_inv = None
    src_pts = None
    
    while True:
        success, frame = cap_road.read()
        if not success:
            time.sleep(0.05)
            continue
        
        h, w, _ = frame.shape
        display_frame = frame.copy()
        
        # ── 1. Extract ROI (bottom 60% = road surface) ──
        roi_y_start = int(h * 0.4)
        roi = frame[roi_y_start:h, 0:w]
        roi_h, roi_w = roi.shape[:2]
        
        # ── 2. Compute perspective transform on first frame ──
        if M is None:
            M, M_inv, src_pts, _ = get_perspective_transform(roi_w, roi_h)
        
        # ── 3. Create bird's-eye view ──
        birdseye = cv2.warpPerspective(roi, M, (roi_w, roi_h))
        
        # ── 4. Image preprocessing for line detection ──
        gray = cv2.cvtColor(birdseye, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        
        # Adaptive threshold handles varying lighting better
        _, thresh = cv2.threshold(blur, 170, 255, cv2.THRESH_BINARY)
        
        # Morphological operations to clean up
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel, iterations=2)
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel, iterations=1)
        
        # ── 5. Find and classify contours ──
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        solid_lines, dashed_lines = classify_lane_lines(contours, roi_w, roi_h)
        
        # ── 6. Compute lane position ──
        pullover_dir, lat_offset, at_shoulder, conf = compute_lane_position(
            solid_lines, dashed_lines, roi_w, roi_h
        )
        
        # Thread-safe update of shared globals
        with vision_lock:
            safe_pullover_direction = pullover_dir
            current_lane_offset = lat_offset
            shoulder_reached = at_shoulder
            lane_confidence = conf
        
        # ── 7. Draw visualization on display frame ──
        
        # Draw classified contours on the bird's-eye view for debug
        birdseye_debug = birdseye.copy()
        for (xc, cnt, x, y, bw, bh) in solid_lines:
            cv2.drawContours(birdseye_debug, [cnt], -1, (0, 255, 0), 2)  # Green = solid
            cv2.putText(birdseye_debug, "SOLID", (x, y - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
        
        for (xc, cnt, x, y, bw, bh) in dashed_lines:
            cv2.drawContours(birdseye_debug, [cnt], -1, (0, 255, 255), 2)  # Yellow = dashed
            cv2.putText(birdseye_debug, "DASH", (x, y - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
        
        # Draw center reference line
        cv2.line(birdseye_debug, (roi_w // 2, 0), (roi_w // 2, roi_h), (255, 0, 255), 1)
        
        # Draw lateral offset arrow
        arrow_y = roi_h // 2
        cam_cx = roi_w // 2
        offset_px = int(lat_offset)
        if abs(offset_px) > 5:
            color = (0, 0, 255) if abs(offset_px) > 50 else (0, 165, 255)
            cv2.arrowedLine(birdseye_debug, (cam_cx, arrow_y),
                            (cam_cx + offset_px, arrow_y), color, 2, tipLength=0.3)
        
        # Resize bird's-eye debug to fit in corner of main display
        be_small = cv2.resize(birdseye_debug, (w // 3, h // 3))
        display_frame[10:10 + be_small.shape[0], w - be_small.shape[1] - 10:w - 10] = be_small
        
        # ── 8. HUD overlays on main frame ──
        # Lane judgment
        lane_text = f"LANE: {'RIGHT' if lat_offset > 0 else 'LEFT'} | PULL {pullover_dir}"
        cv2.putText(display_frame, lane_text, (20, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        
        # Offset magnitude
        cv2.putText(display_frame, f"OFFSET: {lat_offset:.0f}px | CONF: {conf:.0%}",
                    (20, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        
        # Shoulder status
        if at_shoulder:
            cv2.putText(display_frame, ">>> SHOULDER REACHED <<<", (20, 85),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        
        # Maneuver substage overlay
        substage = maneuver_substage
        if substage != "NONE":
            color_map = {
                "SHIFT": (0, 165, 255),
                "STRAIGHTEN": (255, 255, 0),
                "COAST": (0, 255, 255),
                "PARKED": (0, 255, 0)
            }
            sc = color_map.get(substage, (255, 255, 255))
            cv2.putText(display_frame, f"MANEUVER: {substage}", (20, h - 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, sc, 2)
        
        # Draw ROI boundary line on display
        cv2.line(display_frame, (0, roi_y_start), (w, roi_y_start), (100, 100, 100), 1)
        
        # ── 9. YOLOv8 Inference for obstacle detection ──
        results = yolo_model(frame, classes=[2, 5, 7], verbose=False)
        hazard_detected = False
        frame_area = float(w * h)
        
        for result in results:
            for box in result.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                conf_val = float(box.conf[0])
                
                box_area = (x2 - x1) * (y2 - y1)
                if box_area > (frame_area * 0.18):
                    hazard_detected = True
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 0, 255), 3)
                    cv2.putText(display_frame, "COLLISION RISK", (x1, max(25, y1 - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                else:
                    cv2.rectangle(display_frame, (x1, y1), (x2, y2), (0, 255, 255), 2)
                    cv2.putText(display_frame, f"VEHICLE {conf_val:.2f}",
                                (x1, max(25, y1 - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        
        obstacle_detected = hazard_detected
        
        hud_color = (0, 0, 255) if obstacle_detected else (0, 255, 0)
        status_text = "PATH BLOCKED" if obstacle_detected else "PATH CLEAR"
        cv2.putText(display_frame, f"RADAR: {status_text}", (20, h - 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, hud_color, 2)
        
        # ── 10. Encode and publish frame ──
        ret, buffer = cv2.imencode('.jpg', display_frame)
        if ret:
            latest_road_jpeg = buffer.tobytes()


# ============================================================
#  7. DRIVER VISION WORKER (Drowsiness + Closed-Loop FSM)
# ============================================================
def calculate_ear(face_landmarks, w, h):
    lm = face_landmarks if isinstance(face_landmarks, list) else face_landmarks.landmark
    left_top = (lm[386].x * w, lm[386].y * h)
    left_bottom = (lm[374].x * w, lm[374].y * h)
    vertical_dist = math.hypot(left_top[0] - left_bottom[0], left_top[1] - left_bottom[1])
    
    left_inner = (lm[362].x * w, lm[362].y * h)
    left_outer = (lm[263].x * w, lm[263].y * h)
    horizontal_dist = math.hypot(left_inner[0] - left_outer[0], left_inner[1] - left_outer[1])
    
    return vertical_dist / horizontal_dist if horizontal_dist > 0 else 1.0


def driver_vision_worker():
    global current_system_state, current_ear, turn_direction, target_hardware_state
    global simulated_speed, latest_driver_jpeg, obstacle_detected
    global maneuver_stage, alignment_start_time, maneuver_substage
    
    print("[SYSTEM] Driver Vision Thread Initialized.")
    cap_driver = cv2.VideoCapture(1, cv2.CAP_DSHOW)  # 1 = Laptop Webcam
    
    try:
        from mediapipe.tasks import python as mp_python
        from mediapipe.tasks.python import vision
        base_options = mp_python.BaseOptions(model_asset_path='face_landmarker.task')
        options = vision.FaceLandmarkerOptions(
            base_options=base_options,
            output_face_blendshapes=False,
            output_facial_transformation_matrixes=False,
            num_faces=1
        )
        detector = vision.FaceLandmarker.create_from_options(options)
        use_tasks_api = True
        print("[SYSTEM] MediaPipe Tasks API (FaceLandmarker) initialized successfully.")
    except Exception as e:
        use_tasks_api = False
        print(f"[SYSTEM] WARNING: MediaPipe Tasks API failed: {e}. Falling back to OpenCV!")
        face_cascade = cv2.CascadeClassifier(
            cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')
        eye_cascade = cv2.CascadeClassifier(
            cv2.data.haarcascades + 'haarcascade_eye.xml')
    
    eyes_closed_start_time = None
    
    while True:
        success, frame = cap_driver.read()
        if not success:
            time.sleep(0.05)
            continue
        
        frame = cv2.flip(frame, 1)
        h, w, _ = frame.shape
        eyes_closed_now = False
        
        # ── Face / Eye Detection ──
        if use_tasks_api:
            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)
            detection_result = detector.detect(mp_image)
            
            if detection_result.face_landmarks:
                for face_landmarks in detection_result.face_landmarks:
                    current_ear = calculate_ear(face_landmarks, w, h)
                    
                    lm = face_landmarks
                    lt = (int(lm[386].x * w), int(lm[386].y * h))
                    lb = (int(lm[374].x * w), int(lm[374].y * h))
                    cv2.rectangle(frame, (lt[0] - 20, lt[1] - 20),
                                  (lb[0] + 20, lb[1] + 20), (0, 255, 0), 2)
                    
                    if current_ear < EYE_CLOSED_THRESHOLD:
                        eyes_closed_now = True
                        cv2.putText(frame, "DROWSINESS DETECTED", (30, 50),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        else:
            # OpenCV Haar Cascade Fallback
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            faces = face_cascade.detectMultiScale(gray, 1.3, 5)
            
            if len(faces) == 0:
                current_ear = 0.35
            else:
                for (x, y, fw, fh) in faces:
                    roi_gray_top = gray[y:y + int(fh * 0.55), x:x + fw]
                    roi_color_top = frame[y:y + int(fh * 0.55), x:x + fw]
                    
                    eyes = eye_cascade.detectMultiScale(roi_gray_top, 1.1, 5)
                    
                    if len(eyes) == 0:
                        current_ear = 0.15
                        eyes_closed_now = True
                        cv2.putText(frame, "DROWSINESS DETECTED (Fallback)", (30, 50),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                        break
                    else:
                        current_ear = 0.35
                        for (ex, ey, ew, eh) in eyes:
                            cv2.rectangle(roi_color_top, (ex, ey),
                                          (ex + ew, ey + eh), (0, 255, 0), 2)
        
        # ══════════════════════════════════════════════════
        #  CLOSED-LOOP 3-LAYER SECURITY FSM
        # ══════════════════════════════════════════════════
        if eyes_closed_now:
            if eyes_closed_start_time is None:
                eyes_closed_start_time = time.time()
                maneuver_stage = 1
            
            elapsed = time.time() - eyes_closed_start_time
            
            # Read latest vision data thread-safely
            with vision_lock:
                v_pullover_dir = safe_pullover_direction
                v_shoulder = shoulder_reached
                v_offset = current_lane_offset
            
            # ─── LAYER 1: AUDIO WARNING (0 – 2 seconds) ───
            # Buzzer beep only + slight speed reduction
            if maneuver_stage == 1:
                if elapsed < 2.0:
                    current_system_state = "AUDIO_WARNING"
                    target_hardware_state = 'W'
                    simulated_speed = 65          # ~80% of normal
                    turn_direction = "CENTER_LANE"
                    maneuver_substage = "NONE"
                
                # ─── LAYER 2: HAZARD WARNING (2 – 4 seconds) ───
                # Buzzer + hazard lights (both indicators) + more speed reduction
                elif elapsed < 4.0:
                    current_system_state = "HAZARD_WARNING"
                    target_hardware_state = 'H'
                    simulated_speed = 45          # ~55% of normal
                    turn_direction = "CENTER_LANE"
                    maneuver_substage = "NONE"
                
                # ─── LAYER 3: AUTONOMOUS PULLOVER (>4 seconds) ───
                # Transition to active lane shift
                else:
                    maneuver_stage = 2
                    maneuver_substage = "SHIFT"
                    print(f"[FSM] Entering Stage 2: LANE SHIFT → {v_pullover_dir}")
            
            # ─── STAGE 2: ACTIVE LANE SHIFT (S-Curve Part 1) ───
            # Steer towards the nearest solid edge line
            # Use camera feedback to know when we've reached the shoulder
            elif maneuver_stage == 2:
                if obstacle_detected:
                    # Emergency: obstacle in path → hard brake override
                    current_system_state = "AEB_BRAKING"
                    turn_direction = "OBSTACLE_HALT"
                    target_hardware_state = 'B'
                    simulated_speed = 0
                    maneuver_substage = "SHIFT"
                
                elif v_shoulder or elapsed > 8.0:
                    # Shoulder reached (vision feedback) or timeout safety
                    maneuver_stage = 3
                    alignment_start_time = time.time()
                    maneuver_substage = "STRAIGHTEN"
                    print("[FSM] Entering Stage 3a: STRAIGHTEN (counter-steer)")
                
                else:
                    # Active steering towards the edge
                    current_system_state = "LANE_SHIFT"
                    simulated_speed = 35
                    maneuver_substage = "SHIFT"
                    
                    if v_pullover_dir == "LEFT":
                        turn_direction = "LANE_CHANGE_LEFT"
                        target_hardware_state = '<'
                    else:
                        turn_direction = "LANE_CHANGE_RIGHT"
                        target_hardware_state = '>'
            
            # ─── STAGE 3: S-CURVE COMPLETION (Straighten → Coast → Park) ───
            elif maneuver_stage == 3:
                align_elapsed = time.time() - alignment_start_time
                
                # Sub-stage 3a: STRAIGHTEN (counter-steer to cancel turn angle)
                # Duration: ~1.5s — the car counter-steers to become parallel to the edge
                if align_elapsed < 1.5:
                    current_system_state = "ALIGNING"
                    turn_direction = "STRAIGHTENING"
                    simulated_speed = 20
                    maneuver_substage = "STRAIGHTEN"
                    
                    # Counter-steer: if we pulled LEFT, now steer slightly RIGHT to straighten
                    if v_pullover_dir == "LEFT":
                        target_hardware_state = 'S'  # Straighten from left (steer right)
                    else:
                        target_hardware_state = 'Z'  # Straighten from right (steer left)
                
                # Sub-stage 3b: COAST (drive straight very slowly along the edge)
                # Duration: ~2.0s — gentle forward crawl parallel to the solid line
                elif align_elapsed < 3.5:
                    current_system_state = "COASTING"
                    turn_direction = "SHOULDER_CRAWL"
                    target_hardware_state = 'C'
                    simulated_speed = 10
                    maneuver_substage = "COAST"
                
                # Sub-stage 3c: PARKED (full stop, brake lights on, secured)
                else:
                    current_system_state = "PARKED"
                    turn_direction = "SECURED_AT_EDGE"
                    target_hardware_state = 'P'
                    simulated_speed = 0
                    maneuver_substage = "PARKED"
                    
        else:
            # ─── EYES OPEN: Reset everything to normal ───
            eyes_closed_start_time = None
            maneuver_stage = 0
            current_system_state = "NORMAL"
            turn_direction = "CENTER_LANE"
            target_hardware_state = 'R'
            simulated_speed = 80
            maneuver_substage = "NONE"
        
        # ── Draw FSM state on driver frame ──
        state_color = {
            "NORMAL": (0, 255, 0),
            "AUDIO_WARNING": (0, 255, 255),
            "HAZARD_WARNING": (0, 165, 255),
            "LANE_SHIFT": (0, 100, 255),
            "AEB_BRAKING": (0, 0, 255),
            "ALIGNING": (255, 255, 0),
            "COASTING": (255, 200, 0),
            "PARKED": (0, 255, 0),
        }.get(current_system_state, (255, 255, 255))
        
        cv2.putText(frame, f"FSM: {current_system_state}", (10, h - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, state_color, 2)
        cv2.putText(frame, f"CMD: {target_hardware_state} | SPD: {simulated_speed}",
                    (10, h - 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
        
        if maneuver_substage != "NONE":
            cv2.putText(frame, f"MANEUVER: {maneuver_substage}", (10, h - 70),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
        
        ret, buffer = cv2.imencode('.jpg', frame)
        if ret:
            latest_driver_jpeg = buffer.tobytes()


# ============================================================
#  8. FLASK WEB ROUTES
# ============================================================
def generate_driver_stream():
    while True:
        if latest_driver_jpeg is not None:
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + latest_driver_jpeg + b'\r\n')
        time.sleep(0.03)

def generate_road_stream():
    while True:
        if latest_road_jpeg is not None:
            yield (b'--frame\r\n'
                   b'Content-Type: image/jpeg\r\n\r\n' + latest_road_jpeg + b'\r\n')
        time.sleep(0.03)


@app.route('/')
def index():
    return render_template('index.html')

@app.route('/video_feed')
def video_feed():
    return Response(generate_driver_stream(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/video_feed_road')
def video_feed_road():
    return Response(generate_road_stream(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')

@app.route('/telemetry')
def telemetry():
    def generate_telemetry():
        while True:
            with vision_lock:
                v_offset = current_lane_offset
                v_conf = lane_confidence
                v_dir = safe_pullover_direction
            
            json_data = (
                f'{{"ear": {current_ear:.2f}, '
                f'"speed": {simulated_speed}, '
                f'"state": "{target_hardware_state}", '
                f'"system_state": "{current_system_state}", '
                f'"lane_state": "{turn_direction}", '
                f'"obstacle": {str(obstacle_detected).lower()}, '
                f'"pullover_dir": "{v_dir}", '
                f'"lateral_offset": {v_offset:.1f}, '
                f'"lane_confidence": {v_conf:.2f}, '
                f'"maneuver_substage": "{maneuver_substage}"}}'
            )
            yield f"data: {json_data}\n\n"
            time.sleep(0.15)
    
    return Response(generate_telemetry(), mimetype='text/event-stream')


# ============================================================
#  9. IGNITION SEQUENCE
# ============================================================
if __name__ == "__main__":
    threading.Thread(target=udp_worker, daemon=True).start()
    threading.Thread(target=driver_vision_worker, daemon=True).start()
    threading.Thread(target=road_vision_worker, daemon=True).start()
    
    print("=" * 60)
    print("[SYSTEM] ADAS Integrated Pipeline Active")
    print(f"[SYSTEM] Car: {CAR_LENGTH_CM}cm L × {CAR_WIDTH_CM}cm W, Wheelbase: {WHEELBASE_CM}cm")
    print(f"[SYSTEM] Road: {ROAD_WIDTH_CM}cm wide, {ROAD_LENGTH_CM}cm long")
    print(f"[SYSTEM] Lane: {LANE_WIDTH_CM}cm + {EDGE_LINE_CM}cm edge = {FULL_LANE_CM}cm")
    print("[SYSTEM] Access HUD at http://127.0.0.1:5000")
    print("=" * 60)
    app.run(host='0.0.0.0', port=5000, threaded=True, debug=False)