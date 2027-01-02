# ESP32-CAM Red Object Tracking Pan-Tilt Laser

A camera-guided pan-tilt system that follows a red object and switches on a laser once the target is locked.

Built as an Embedded Systems group project at Hansraj College, University of Delhi.

![Side view](images/side_view.jpg)

## How it works
ESP32-CAM (Wi-Fi video) -> Python + OpenCV (detection) -> USB serial -> Arduino Uno -> servos and laser

## Features
- HSV-based red colour detection
- Smoothed proportional servo control
- Lock/unlock hysteresis for the laser
- Laser fail-safe on serial timeout

## Wiring
| Part | Arduino pin |
|---|---|
| Pan servo | D9 |
| Tilt servo | D10 |
| Laser (S) | D11 |

Power the servos from a separate 5-6 V supply and join all grounds.

## Setup
1. Flash the ESP32-CAM with the `CameraWebServer` example from the ESP32 Arduino package.
2. Upload `arduino/pan_tilt_laser_controller` to the Uno.
3. `pip install -r requirements.txt`
4. Set `SERIAL_PORT` and `CAMERA_URL` in `python/red_object_tracker.py`.
5. `python python/red_object_tracker.py`

Never point the laser at anyone's eyes.
