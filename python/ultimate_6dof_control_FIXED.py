# ultimate_6dof_control_FIXED.py
# Anti-freeze version: safer camera thread + throttled serial writes + tolerant MediaPipe tracking.
# MIMICRY-ACCURATE: CH1 now follows arm raise/lower.
# CH2 now follows elbow flexion/extension.
# CH3 pitch tightened so wrist-up = robot vertical, wrist-flexed = robot horizontal.
# CH4 roll follows wrist pronation/supination.
#
# Serial protocol:
# "<angle>\n"  -> CH5 gripper
# "R<angle>\n" -> CH4 roll
# "P<angle>\n" -> CH3 pitch
# "B<angle>\n" -> CH0 base
# "E<angle>\n" -> CH2 elbow flexion/extension
# "D<angle>\n" -> CH1 arm raise/lower


import time
import math
import cv2
import serial
import mediapipe as mp
import threading
from serial.tools import list_ports




def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x




def map_range(x, in_min, in_max, out_min, out_max):
    if (in_max - in_min) == 0:
        return out_min
    t = (x - in_min) / (in_max - in_min)
    t = clamp(t, 0.0, 1.0)
    return out_min + (out_max - out_min) * t




def dist(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1])




def vec_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])




def vec_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )




def vec_norm(v):
    return math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2)




def vec_normalize(v):
    n = vec_norm(v)
    if n < 1e-8:
        return (0.0, 0.0, 0.0)
    return (v[0] / n, v[1] / n, v[2] / n)




def compute_roll_signal(lm):
    wrist3 = (lm[0].x, lm[0].y, lm[0].z)
    index3 = (lm[5].x, lm[5].y, lm[5].z)
    middle3 = (lm[9].x, lm[9].y, lm[9].z)
    pinky3 = (lm[17].x, lm[17].y, lm[17].z)


    wrist2 = (lm[0].x, lm[0].y)
    index2 = (lm[5].x, lm[5].y)
    middle2 = (lm[9].x, lm[9].y)
    pinky2 = (lm[17].x, lm[17].y)


    palm_span = dist(index2, pinky2)
    palm_len = dist(wrist2, middle2)
    hand_size = max(0.04, 0.5 * palm_span + 0.5 * palm_len)


    if palm_span < 0.02:
        return 0.0, 0.0


    v_index = vec_sub(index3, wrist3)
    v_pinky = vec_sub(pinky3, wrist3)
    normal = vec_normalize(vec_cross(v_index, v_pinky))


    z_delta = (index3[2] - pinky3[2]) / max(hand_size, 1e-6)
    z_delta = clamp(z_delta, -1.2, 1.2)


    normal_z = clamp(normal[2], -1.0, 1.0)


    dx = index2[0] - pinky2[0]
    dy = index2[1] - pinky2[1]
    slope = dy / (abs(dx) + 1e-6)
    slope = clamp(slope, -0.9, 0.9)


    # Mostly depth/3D geometry with a small 2D assist.
    signal = 0.64 * z_delta + 0.26 * normal_z + 0.10 * slope


    size_conf = clamp(map_range(palm_span, 0.025, 0.11, 0.0, 1.0), 0.0, 1.0)
    conf = clamp(0.7 * size_conf + 0.3 * clamp(vec_norm(normal), 0.0, 1.0), 0.0, 1.0)
    return signal, conf




def angle_at(b, a, c):
    bax = a[0] - b[0]
    bay = a[1] - b[1]
    bcx = c[0] - b[0]
    bcy = c[1] - b[1]
    dot = bax * bcx + bay * bcy
    na = math.hypot(bax, bay)
    nc = math.hypot(bcx, bcy)
    if na < 1e-6 or nc < 1e-6:
        return 180.0
    cosv = dot / (na * nc)
    cosv = clamp(cosv, -1.0, 1.0)
    return math.degrees(math.acos(cosv))




class OneEuro:
    def __init__(self, min_cutoff=1.0, beta=0.03, d_cutoff=1.0, init=90.0):
        self.min_cutoff = float(min_cutoff)
        self.beta = float(beta)
        self.d_cutoff = float(d_cutoff)
        self.x_prev = float(init)
        self.dx_prev = 0.0
        self.t_prev = None


    @staticmethod
    def _alpha(dt, cutoff):
        r = 2.0 * math.pi * cutoff * dt
        return r / (r + 1.0) if r > 0 else 1.0


    def update(self, x, t):
        x = float(x)
        if self.t_prev is None:
            self.t_prev = t
            self.x_prev = x
            self.dx_prev = 0.0
            return x
        dt = max(1e-6, t - self.t_prev)
        self.t_prev = t
        dx = (x - self.x_prev) / dt
        a_d = self._alpha(dt, self.d_cutoff)
        dx_hat = a_d * dx + (1.0 - a_d) * self.dx_prev
        self.dx_prev = dx_hat
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(dt, cutoff)
        x_hat = a * x + (1.0 - a) * self.x_prev
        self.x_prev = x_hat
        return x_hat




class CameraStream:
    def __init__(self, cam_index=0, width=640, height=480, fps=30):
        # DSHOW is usually best on Windows. If it fails, fall back to default backend.
        self.cap = cv2.VideoCapture(cam_index, cv2.CAP_DSHOW)
        if not self.cap.isOpened():
            self.cap = cv2.VideoCapture(cam_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera index {cam_index}")


        try:
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")
            self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        except Exception:
            pass


        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
        self.cap.set(cv2.CAP_PROP_FPS, float(fps))
        try:
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass


        self.frame = None
        self.ok = False
        self.last_good = 0.0
        self.lock = threading.Lock()
        self.stopped = False
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()


    def _reader(self):
        while not self.stopped:
            ok, frame = self.cap.read()
            now = time.time()
            with self.lock:
                self.ok = bool(ok)
                if ok and frame is not None:
                    self.frame = frame
                    self.last_good = now
            # Without a tiny sleep, this reader can spin aggressively when the camera stalls.
            if not ok:
                time.sleep(0.01)
            else:
                time.sleep(0.001)


    def read(self):
        with self.lock:
            if self.frame is None:
                return False, None
            # Return the most recent good frame even if one read cycle failed.
            fresh = (time.time() - self.last_good) < 0.75
            return fresh, self.frame.copy()


    def release(self):
        self.stopped = True
        try:
            self.t.join(timeout=0.2)
        except Exception:
            pass
        self.cap.release()




class SafeSerial:
    def __init__(self, port, baud=115200):
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=0.01, write_timeout=0.02)
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()
        self.last_error_t = 0.0


    def write_line(self, text):
        try:
            self.ser.write((text + "\n").encode("ascii"))
            return True
        except (serial.SerialTimeoutException, serial.SerialException, OSError) as exc:
            now = time.time()
            if now - self.last_error_t > 1.0:
                print(f"Serial write skipped: {exc}")
                self.last_error_t = now
            return False


    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass




def auto_detect_port():
    ports = list(list_ports.comports())
    if not ports:
        raise RuntimeError("No serial ports found. Plug in Arduino and try again.")
    if len(ports) == 1:
        return ports[0].device
    preferred = []
    for p in ports:
        desc = (p.description or "").lower()
        if ("arduino" in desc or "ch340" in desc or "usb serial" in desc
                or "cp210" in desc or "ftdi" in desc):
            preferred.append(p.device)
    return preferred[0] if preferred else ports[0].device




def unwrap_angle_deg(prev, new):
    if prev is None:
        return new
    while new - prev > 90:
        new -= 180
    while prev - new > 90:
        new += 180
    return new




def main():
    WIDTH, HEIGHT, CAM_FPS = 640, 480, 30
    SEND_HZ = 25.0  # Lowered to prevent Arduino serial backlog/freezing
    SEND_DT = 1.0 / SEND_HZ


    DB_BASE = 1.5
    DB_GRIP = 1.5
    DB_ROLL = 2.0
    DB_PITCH = 1.5
    DB_ELBOW = 2.0
    DB_DEPTH = 1.5


    MIN_STEP_SEND = 2
    DRAW_LANDMARKS = True
    PROCESS_POSE_EVERY_N_FRAMES = 2  # Pose is heavy; run it every other frame and reuse last result.


    try:
        cv2.setUseOptimized(True)
        cv2.setNumThreads(0)
    except Exception:
        pass


    port = auto_detect_port()
    ser = SafeSerial(port, 115200)


    cam = CameraStream(0, width=WIDTH, height=HEIGHT, fps=CAM_FPS)


    mp_hands = mp.solutions.hands
    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        model_complexity=1,
        min_detection_confidence=0.55,
        min_tracking_confidence=0.55,
    )


    mp_pose = mp.solutions.pose
    pose = mp_pose.Pose(
        static_image_mode=False,
        model_complexity=1,
        smooth_landmarks=True,
        enable_segmentation=False,
        min_detection_confidence=0.55,
        min_tracking_confidence=0.55,
    )


    # -------- calibration ranges --------
    PINCH_MIN, PINCH_MAX = 0.02, 0.20
    ROLL_SIGNAL_MIN, ROLL_SIGNAL_MAX = -0.78, 0.78
    ROLL_SERVO_MIN, ROLL_SERVO_MAX = 25, 155
    ROLL_DEADZONE_SIGNAL = 0.07
    ROLL_NEUTRAL_TRACK = 0.015
    HANDSPAN_MIN = 0.06


    # CH3 pitch:
    # In normalized image coords (Y goes DOWN), if hand is held with fingers up:
    #   - index tip ABOVE wrist  -> (index.y - wrist.y) is NEGATIVE -> wrist neutral/extended
    #   - index tip BELOW wrist  -> POSITIVE -> wrist flexed down
    PITCH_NORM_MIN, PITCH_NORM_MAX = -1.2, 1.2
    PITCH_SERVO_UP = 160
    PITCH_SERVO_DOWN = 30


    BASE_X_MIN, BASE_X_MAX = 0.20, 0.80


    # CH1 arm raise/lower mapping.
    # Wrist above shoulder -> CH1 rises.
    # Wrist below shoulder / deliberately bent downward -> CH1 lowers.
    ARM_RISE_MIN = -0.4
    ARM_RISE_MAX = 1.2


    # CH2 elbow flexion/extension mapping.
    # Bent elbow -> folded.
    # Straight elbow -> extended.
    ELBOW_STRAIGHT_MIN = 70.0
    ELBOW_STRAIGHT_MAX = 175.0


    ELBOW_SERVO_EXTENDED = 35
    ELBOW_SERVO_FOLDED = 145


    VIS_ENTER = 0.65
    VIS_EXIT = 0.45
    pose_locked = False


    # -------- CH1 output limits --------
    DEPTH_NEUTRAL_SERVO = 90
    DEPTH_SERVO_MIN, DEPTH_SERVO_MAX = 40, 140
    DEPTH_RELATIVE_GAIN = 750.0
    DEPTH_DEADZONE = 0.010
    DEPTH_MAX_DEG_PER_SEC = 70.0
    INVERT_DEPTH_CH1 = False


    depth_baseline = None
    depth_last_t = None


    # -------- filters --------
    f_grip = OneEuro(min_cutoff=1.0, beta=0.03, init=90)
    f_roll = OneEuro(min_cutoff=0.55, beta=0.012, init=90)
    f_pitch = OneEuro(min_cutoff=1.0, beta=0.03, init=90)
    f_base = OneEuro(min_cutoff=1.0, beta=0.04, init=90)
    f_elbow = OneEuro(min_cutoff=0.7, beta=0.02, init=90)
    f_depth = OneEuro(min_cutoff=0.9, beta=0.02, init=DEPTH_NEUTRAL_SERVO)


    grip_out = roll_out = pitch_out = base_out = elbow_out = 90.0
    depth_out = float(DEPTH_NEUTRAL_SERVO)


    last_sent = {"G": 90, "R": 90, "P": 90, "B": 90, "E": 90, "D": DEPTH_NEUTRAL_SERVO}
    roll_neutral = 0.0
    last_send_t = 0.0
    frame_count = 0
    last_pose_result = None
    no_frame_sleep = 0.01


    print(f"Using COM port: {port} @ 115200")
    print("CH1 = arm raise/lower, CH2 = elbow flexion/extension.")
    print("L = toggle landmarks, ESC = quit.")


    try:
        while True:
            ok, frame = cam.read()
            if not ok or frame is None:
                time.sleep(no_frame_sleep)
                continue


            frame_count += 1
            frame = cv2.flip(frame, 1)
            t_now = time.time()


            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            rgb.flags.writeable = False
            res_h = hands.process(rgb)


            # Pose is the expensive part. Reusing it for one frame keeps control alive
            # and avoids the common MediaPipe/serial slowdown after a few seconds.
            if frame_count % PROCESS_POSE_EVERY_N_FRAMES == 0 or last_pose_result is None:
                last_pose_result = pose.process(rgb)
            res_p = last_pose_result


            hand_depth_size = None
            dbg_rise = None
            dbg_straight = None
            dbg_reach = None


            # ---------------- HANDS ----------------
            if res_h.multi_hand_landmarks:
                lm = res_h.multi_hand_landmarks[0].landmark
                wrist = (lm[0].x, lm[0].y)
                thumb_tip = (lm[4].x, lm[4].y)
                index_mcp = (lm[5].x, lm[5].y)
                index_tip = (lm[8].x, lm[8].y)
                middle_mcp = (lm[9].x, lm[9].y)
                pinky_mcp = (lm[17].x, lm[17].y)


                palm_span = dist(index_mcp, pinky_mcp)
                wrist_to_middle = dist(wrist, middle_mcp)
                hand_size = max(0.04, (0.5 * palm_span) + (0.5 * wrist_to_middle))


                # CH0 base
                base_raw = clamp(map_range(wrist[0], BASE_X_MIN, BASE_X_MAX, 0, 180), 0, 180)
                base_out = clamp(f_base.update(base_raw, t_now), 0, 180)


                # CH5 gripper
                pinch = dist(thumb_tip, index_tip)
                g_raw = int(map_range(pinch, PINCH_MIN, PINCH_MAX, 0, 180))
                g_raw = clamp(g_raw, 0, 180)
                g_raw = 180- g_raw
                grip_out = clamp(f_grip.update(g_raw, t_now), 0, 180)


                # CH4 roll: wrist pronation/supination
                if palm_span >= HANDSPAN_MIN:
                    roll_signal, roll_conf = compute_roll_signal(lm)


                    # Slowly track neutral drift only near center.
                    if abs(roll_signal - roll_neutral) < 0.46:
                        roll_neutral = ((1.0 - ROLL_NEUTRAL_TRACK) * roll_neutral) + (ROLL_NEUTRAL_TRACK * roll_signal)


                    corrected_roll = roll_signal - roll_neutral


                    # Keep motion available even at lower confidence, but reduce gain.
                    if roll_conf < 0.14:
                        corrected_roll *= 0.35


                    if abs(corrected_roll) < ROLL_DEADZONE_SIGNAL:
                        corrected_roll = 0.0


                    corrected_roll = clamp(corrected_roll, ROLL_SIGNAL_MIN, ROLL_SIGNAL_MAX)


                    # CH4 direction preserved (negative signal -> higher servo angle).
                    r_raw = map_range(
                        corrected_roll,
                        ROLL_SIGNAL_MIN,
                        ROLL_SIGNAL_MAX,
                        ROLL_SERVO_MAX,
                        ROLL_SERVO_MIN,
                    )


                    r_raw = clamp(r_raw, ROLL_SERVO_MIN, ROLL_SERVO_MAX)
                    roll_out = clamp(f_roll.update(r_raw, t_now), 0, 180)


                # CH3 pitch: wrist flexion / extension
                # Uses hand direction from wrist -> middle MCP and wrist -> index MCP.
                # This is more reliable than index fingertip alone, especially when fingers are curled.
                hand_axis_x = middle_mcp[0] - wrist[0]
                hand_axis_y = middle_mcp[1] - wrist[1]


                index_axis_x = index_mcp[0] - wrist[0]
                index_axis_y = index_mcp[1] - wrist[1]


                # Blend middle-finger base and index-finger base for stable wrist orientation.
                axis_x = (0.65 * hand_axis_x) + (0.35 * index_axis_x)
                axis_y = (0.65 * hand_axis_y) + (0.35 * index_axis_y)


                # Image coordinates: y goes down.
                # Negative axis_y = hand points upward / wrist extension.
                # Positive axis_y = hand flexes downward / wrist flexion.
                wrist_pitch_angle = math.degrees(math.atan2(axis_y, abs(axis_x) + 1e-6))
                wrist_pitch_angle = clamp(wrist_pitch_angle, -75.0, 75.0)


                # CH3 direction flipped: reverse wrist flexion/extension servo output.
                p_raw = map_range(
                    wrist_pitch_angle,
                    -75.0,
                    75.0,
                    PITCH_SERVO_DOWN,
                    PITCH_SERVO_UP
                )


                p_raw = clamp(p_raw, 0, 180)
                pitch_out = clamp(f_pitch.update(p_raw, t_now), 0, 180)


                # CH1 is now controlled by arm raise/lower in the POSE section.
                hand_depth_size = hand_size


                if DRAW_LANDMARKS:
                    mp.solutions.drawing_utils.draw_landmarks(
                        frame, res_h.multi_hand_landmarks[0], mp_hands.HAND_CONNECTIONS
                    )




            # ---------------- POSE: COMPLEX CH1 ARM RAISE + CH2 ELBOW FLEXION ----------------
            if res_p.pose_landmarks:
                plm = res_p.pose_landmarks.landmark


                # MediaPipe pose landmarks:
                # Right: shoulder=12, elbow=14, wrist=16
                # Left:  shoulder=11, elbow=13, wrist=15
                # Hips:  left=23, right=24


                right_shoulder, right_elbow, right_wrist = plm[12], plm[14], plm[16]
                left_shoulder, left_elbow, left_wrist = plm[11], plm[13], plm[15]
                left_hip, right_hip = plm[23], plm[24]


                # -------------------------------------------------
                # Choose the better-tracked arm automatically.
                # This prevents "elbow OFF" when one side is partly hidden.
                # -------------------------------------------------
                right_vis = (
                    right_shoulder.visibility +
                    right_elbow.visibility +
                    right_wrist.visibility
                ) / 3.0


                left_vis = (
                    left_shoulder.visibility +
                    left_elbow.visibility +
                    left_wrist.visibility
                ) / 3.0


                if right_vis >= left_vis:
                    s_lm, e_lm, w_lm = right_shoulder, right_elbow, right_wrist
                    opposite_shoulder = left_shoulder
                    arm_side = "R"
                    min_vis = min(
                        right_shoulder.visibility,
                        right_elbow.visibility,
                        right_wrist.visibility
                    )
                else:
                    s_lm, e_lm, w_lm = left_shoulder, left_elbow, left_wrist
                    opposite_shoulder = right_shoulder
                    arm_side = "L"
                    min_vis = min(
                        left_shoulder.visibility,
                        left_elbow.visibility,
                        left_wrist.visibility
                    )


                # More tolerant lock.
                # This reduces the chance of "elbow OFF".
                VIS_ENTER_COMPLEX = 0.45
                VIS_EXIT_COMPLEX = 0.25


                if not pose_locked and min_vis >= VIS_ENTER_COMPLEX:
                    pose_locked = True
                elif pose_locked and min_vis < VIS_EXIT_COMPLEX:
                    pose_locked = False


                if pose_locked:
                    shoulder = (s_lm.x, s_lm.y)
                    elbow = (e_lm.x, e_lm.y)
                    wrist_p = (w_lm.x, w_lm.y)
                    opp_shoulder = (opposite_shoulder.x, opposite_shoulder.y)
                    lhip = (left_hip.x, left_hip.y)
                    rhip = (right_hip.x, right_hip.y)


                    # -------------------------------------------------
                    # Body scale.
                    # Uses shoulder width and torso height so the result
                    # stays stable when you move closer/farther from camera.
                    # -------------------------------------------------
                    shoulder_width = dist(shoulder, opp_shoulder)
                    hip_center = ((lhip[0] + rhip[0]) * 0.5, (lhip[1] + rhip[1]) * 0.5)
                    torso_height = dist(shoulder, hip_center)


                    torso_scale = max(0.06, (0.55 * shoulder_width) + (0.45 * torso_height))


                    # -------------------------------------------------
                    # CH1 = ARM RAISE / LOWER
                    #
                    # This is more complex than just wrist height.
                    # It combines:
                    # 1. wrist height above shoulder
                    # 2. elbow height above shoulder
                    # 3. upper-arm elevation angle
                    # 4. forearm elevation angle
                    #
                    # Result:
                    # - arm raised straight up -> CH1 rises
                    # - arm bent downward -> CH1 lowers
                    # - elbow deliberately dropped -> CH1 drops
                    # -------------------------------------------------


                    wrist_rise = (shoulder[1] - wrist_p[1]) / torso_scale
                    elbow_rise = (shoulder[1] - elbow[1]) / torso_scale


                    upper_arm_dx = elbow[0] - shoulder[0]
                    upper_arm_dy = elbow[1] - shoulder[1]
                    forearm_dx = wrist_p[0] - elbow[0]
                    forearm_dy = wrist_p[1] - elbow[1]


                    # In image coordinates, y goes down.
                    # Negative dy means the limb segment is going upward.
                    upper_arm_elev = math.degrees(math.atan2(-upper_arm_dy, abs(upper_arm_dx) + 1e-6))
                    forearm_elev = math.degrees(math.atan2(-forearm_dy, abs(forearm_dx) + 1e-6))


                    wrist_rise_norm = clamp(map_range(wrist_rise, -0.45, 1.45, 0.0, 1.0), 0.0, 1.0)
                    elbow_rise_norm = clamp(map_range(elbow_rise, -0.35, 1.05, 0.0, 1.0), 0.0, 1.0)
                    upper_elev_norm = clamp(map_range(upper_arm_elev, -70.0, 85.0, 0.0, 1.0), 0.0, 1.0)
                    forearm_elev_norm = clamp(map_range(forearm_elev, -80.0, 85.0, 0.0, 1.0), 0.0, 1.0)


                    # Weighted blend.
                    # Upper arm and elbow matter more, so CH1 does not stay static
                    # just because the wrist is high.
                    arm_raise_score = (
                        0.30 * wrist_rise_norm +
                        0.30 * elbow_rise_norm +
                        0.25 * upper_elev_norm +
                        0.15 * forearm_elev_norm
                    )


                    arm_raise_score = clamp(arm_raise_score, 0.0, 1.0)


                    # CH1 direction flipped:
                    # arm_raise_score high = arm raised, but this servo needs the opposite angle.
                    d_target = map_range(
                        arm_raise_score,
                        0.0,
                        1.0,
                        DEPTH_SERVO_MAX,
                        DEPTH_SERVO_MIN
                    )


                    d_filtered = f_depth.update(d_target, t_now)


                    if depth_last_t is None:
                        dt_depth = 1.0 / CAM_FPS
                    else:
                        dt_depth = max(1e-3, t_now - depth_last_t)
                    depth_last_t = t_now


                    max_change = DEPTH_MAX_DEG_PER_SEC * dt_depth
                    change = clamp(d_filtered - depth_out, -max_change, max_change)
                    depth_out = clamp(depth_out + change, DEPTH_SERVO_MIN, DEPTH_SERVO_MAX)


                    # -------------------------------------------------
                    # CH2 = ELBOW FLEXION / EXTENSION
                    #
                    # More accurate elbow detection:
                    # - Uses shoulder-elbow-wrist angle.
                    # - Bent elbow -> folded servo.
                    # - Straight elbow -> extended servo.
                    # -------------------------------------------------


                    elbow_angle = angle_at(elbow, shoulder, wrist_p)
                    elbow_angle = clamp(elbow_angle, 45.0, 178.0)


                    # 45 degrees = very bent
                    # 178 degrees = almost straight
                    elbow_bend_norm = clamp(
                        map_range(elbow_angle, 45.0, 178.0, 1.0, 0.0),
                        0.0,
                        1.0
                    )


                    e_raw = map_range(
                        elbow_bend_norm,
                        0.0,
                        1.0,
                        ELBOW_SERVO_EXTENDED,
                        ELBOW_SERVO_FOLDED
                    )


                    e_raw = clamp(e_raw, 0, 180)
                    elbow_out = clamp(f_elbow.update(e_raw, t_now), 0, 180)


                    dbg_rise = arm_raise_score
                    dbg_straight = elbow_angle
                    dbg_reach = e_raw


                if DRAW_LANDMARKS:
                    mp.solutions.drawing_utils.draw_landmarks(
                        frame,
                        res_p.pose_landmarks,
                        mp_pose.POSE_CONNECTIONS
                    )


            # ---------------- SEND ----------------
            if (t_now - last_send_t) >= SEND_DT:
                G = int(round(grip_out))
                R = int(round(roll_out))
                P = int(round(pitch_out))
                B = int(round(base_out))
                E = int(round(elbow_out))
                D = int(round(depth_out))


                # Send only changed values, at a capped rate. Each successful write updates
                # last_sent; failed writes do not block the vision loop.
                if abs(G - last_sent["G"]) >= max(MIN_STEP_SEND, int(DB_GRIP)):
                    if ser.write_line(f"{G}"):
                        last_sent["G"] = G
                if abs(R - last_sent["R"]) >= max(MIN_STEP_SEND, int(DB_ROLL)):
                    if ser.write_line(f"R{R}"):
                        last_sent["R"] = R
                if abs(P - last_sent["P"]) >= max(MIN_STEP_SEND, int(DB_PITCH)):
                    if ser.write_line(f"P{P}"):
                        last_sent["P"] = P
                if abs(B - last_sent["B"]) >= max(MIN_STEP_SEND, int(DB_BASE)):
                    if ser.write_line(f"B{B}"):
                        last_sent["B"] = B
                if abs(E - last_sent["E"]) >= max(MIN_STEP_SEND, int(DB_ELBOW)):
                    if ser.write_line(f"E{E}"):
                        last_sent["E"] = E
                if abs(D - last_sent["D"]) >= max(MIN_STEP_SEND, int(DB_DEPTH)):
                    if ser.write_line(f"D{D}"):
                        last_sent["D"] = D


                last_send_t = t_now


            # ---------------- UI ----------------
            cv2.putText(frame, f"CH0 base(B)={int(base_out)}", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(frame, f"CH5 grip(G)={int(grip_out)}", (10, 58),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(frame, f"CH4 roll(R)={int(roll_out)}", (10, 86),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(frame, f"CH3 pitch(P)={int(pitch_out)}", (10, 114),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(frame, f"CH1 arm raise(D)={int(depth_out)}", (10, 142),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(frame, f"CH2 elbow flex(E)={int(elbow_out)} {'LOCK' if pose_locked else 'OFF'}",
                        (10, 170), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(frame, f"port={port}", (10, 198),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)


            if dbg_reach is not None:
                cv2.putText(
                    frame,
                    f"raise={dbg_rise:.2f} elbow_angle={dbg_straight:.1f} ch2={dbg_reach:.1f}",
                    (10, 226), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2,
                )


            cv2.putText(frame, "L=landmarks | ESC=quit",
                        (10, HEIGHT - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)


            cv2.imshow("ULTIMATE 6DOF Control - Mimicry", frame)


            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                break
            if key == ord("c"):
                depth_baseline = None
                depth_last_t = None
                depth_out = float(DEPTH_NEUTRAL_SERVO)
                f_depth = OneEuro(min_cutoff=0.9, beta=0.02, init=DEPTH_NEUTRAL_SERVO)
                last_sent["D"] = DEPTH_NEUTRAL_SERVO
                print("Depth baseline reset.")
            if key == ord("l"):
                DRAW_LANDMARKS = not DRAW_LANDMARKS


    finally:
        cam.release()
        hands.close()
        pose.close()
        cv2.destroyAllWindows()
        ser.close()




if __name__ == "__main__":
    main()

