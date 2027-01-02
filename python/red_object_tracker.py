"""Track a red object with an ESP32-CAM and drive a pan-tilt laser via Arduino.

Keys: q quit | + / - speed | w a s d move aim point
"""
import threading
import time
import urllib.request

import cv2
import numpy as np
import serial

SERIAL_PORT = "COM9"                                # change to your Arduino port
BAUD_RATE = 115200
CAMERA_URL = "http://192.168.137.117:81/stream"     # change to your ESP32-CAM IP
FRAME_WIDTH, FRAME_HEIGHT = 480, 360
HOME_PAN, HOME_TILT = 90.0, 90.0
PAN_MIN, PAN_MAX = 10.0, 170.0
TILT_MIN, TILT_MAX = 15.0, 165.0
AIM_OFFSET_X, AIM_OFFSET_Y = -6, 14
MIN_RED_AREA = 450
LOCK_RADIUS_PX, UNLOCK_RADIUS_PX, FINE_DEADBAND_PX = 48, 62, 3
LOCK_STABLE_SECONDS = 0.12
EMA_ALPHA, KP_PAN, KP_TILT = 0.35, 0.018, 0.018
MAX_STEP_DEG, RETURN_STEP_DEG = 1.15, 0.85
PAN_DIRECTION, TILT_DIRECTION = 1.0, 1.0            # use -1.0 if an axis moves the wrong way
SEND_INTERVAL, HEARTBEAT = 0.05, 0.5


class MJPEGReader:
    """Reads the camera stream in a background thread and keeps the newest frame."""

    def __init__(self, url):
        self.url = url
        self.frame = None
        self.stamp = 0.0
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                with urllib.request.urlopen(self.url, timeout=5) as stream:
                    data = b""
                    while True:
                        chunk = stream.read(4096)
                        if not chunk:
                            break
                        data += chunk
                        start = data.find(b"\xff\xd8")
                        end = data.find(b"\xff\xd9", start + 2)
                        if start != -1 and end != -1:
                            jpg = np.frombuffer(data[start:end + 2], np.uint8)
                            data = data[end + 2:]
                            img = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
                            if img is not None:
                                with self.lock:
                                    self.frame, self.stamp = img, time.time()
            except OSError as err:
                print("Camera error:", err)
                time.sleep(1)

    def read(self):
        with self.lock:
            if self.frame is None or time.time() - self.stamp > 1.0:
                return None
            return self.frame.copy()


def detect_red_object(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    m1 = cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255]))
    m2 = cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255]))
    mask = cv2.morphologyEx(cv2.bitwise_or(m1, m2), cv2.MORPH_OPEN,
                            np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return False, 0, 0, None, mask
    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < MIN_RED_AREA:
        return False, 0, 0, None, mask
    mom = cv2.moments(largest)
    if mom["m00"] == 0:
        return False, 0, 0, None, mask
    cx, cy = int(mom["m10"] / mom["m00"]), int(mom["m01"] / mom["m00"])
    return True, cx, cy, cv2.boundingRect(largest), mask


def clamp(value, low, high):
    return max(low, min(high, value))


def main():
    arduino = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.1)
    time.sleep(2)  # Uno resets when the port opens
    camera = MJPEGReader(CAMERA_URL)
    pan, tilt = HOME_PAN, HOME_TILT
    off_x, off_y, speed = AIM_OFFSET_X, AIM_OFFSET_Y, 1.0
    smooth, inside_since, laser = None, None, 0
    last_send, last_packet = 0.0, ""

    try:
        while True:
            frame = camera.read()
            if frame is None:
                # No fresh video: laser off
                laser, smooth, inside_since = 0, None, None
                view = np.zeros((FRAME_HEIGHT, FRAME_WIDTH, 3), np.uint8)
                cv2.putText(view, "Waiting for camera...", (100, 180),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            else:
                view = cv2.flip(cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT)), 1)
                aim = (FRAME_WIDTH // 2 + off_x, FRAME_HEIGHT // 2 + off_y)
                found, cx, cy, box, _ = detect_red_object(view)
                if found:
                    if smooth is None:
                        smooth = (cx, cy)
                    smooth = (EMA_ALPHA * cx + (1 - EMA_ALPHA) * smooth[0],
                              EMA_ALPHA * cy + (1 - EMA_ALPHA) * smooth[1])
                    ex, ey = smooth[0] - aim[0], smooth[1] - aim[1]
                    limit = MAX_STEP_DEG * speed
                    if abs(ex) > FINE_DEADBAND_PX:
                        pan += PAN_DIRECTION * clamp(KP_PAN * speed * ex, -limit, limit)
                    if abs(ey) > FINE_DEADBAND_PX:
                        tilt += TILT_DIRECTION * clamp(KP_TILT * speed * ey, -limit, limit)
                    radius = UNLOCK_RADIUS_PX if laser else LOCK_RADIUS_PX
                    if np.hypot(ex, ey) <= radius:
                        inside_since = inside_since or time.time()
                        laser = int(time.time() - inside_since >= LOCK_STABLE_SECONDS)
                    else:
                        inside_since, laser = None, 0
                    x, y, w, h = box
                    cv2.rectangle(view, (x, y), (x + w, y + h), (0, 255, 0), 2)
                else:
                    smooth, inside_since, laser = None, None, 0
                    step = RETURN_STEP_DEG * speed
                    pan += clamp(HOME_PAN - pan, -step, step)
                    tilt += clamp(HOME_TILT - tilt, -step, step)
                cv2.drawMarker(view, aim, (255, 255, 0), cv2.MARKER_CROSS, 20, 2)

            pan, tilt = clamp(pan, PAN_MIN, PAN_MAX), clamp(tilt, TILT_MIN, TILT_MAX)
            packet = f"P{round(pan)},T{round(tilt)},L{laser}\n"
            now = time.time()
            if now - last_send >= SEND_INTERVAL and (packet != last_packet or now - last_send >= HEARTBEAT):
                arduino.write(packet.encode())
                last_send, last_packet = now, packet

            cv2.imshow("Red Object Tracker", view)
            key = cv2.waitKey(10) & 0xFF
            if key == ord("q"):
                break
            if key in (ord("+"), ord("=")):
                speed = min(speed + 0.1, 2.0)
            if key == ord("-"):
                speed = max(speed - 0.1, 0.3)
            off_y += (key == ord("s")) - (key == ord("w"))
            off_x += (key == ord("d")) - (key == ord("a"))
    finally:
        arduino.write(f"P{round(pan)},T{round(tilt)},L0\n".encode())
        arduino.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
