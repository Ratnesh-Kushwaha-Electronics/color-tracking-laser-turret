// Pan-tilt servo and laser controller (Arduino Uno)
// Serial command format: P<pan>,T<tilt>,L<laser>
#include <Servo.h>

const byte PAN_PIN = 9, TILT_PIN = 10, LASER_PIN = 11;
const int HOME_PAN = 90, HOME_TILT = 90;
const int PAN_MIN = 10, PAN_MAX = 170, TILT_MIN = 15, TILT_MAX = 165;
const unsigned long SERIAL_TIMEOUT_MS = 2500;

Servo panServo, tiltServo;
int currentPan = HOME_PAN, currentTilt = HOME_TILT, currentLaser = 0;
unsigned long lastValidPacketMs = 0;
char inputLine[40];
byte inputIndex = 0;

void setLaser(int state) {
  int s = (state == 1) ? 1 : 0;
  if (s != currentLaser) {
    currentLaser = s;
    digitalWrite(LASER_PIN, s ? HIGH : LOW);
  }
}

void applyCommand(int pan, int tilt, int laser) {
  pan = constrain(pan, PAN_MIN, PAN_MAX);
  tilt = constrain(tilt, TILT_MIN, TILT_MAX);
  if (pan != currentPan) { currentPan = pan; panServo.write(currentPan); }
  if (tilt != currentTilt) { currentTilt = tilt; tiltServo.write(currentTilt); }
  setLaser(laser);
  lastValidPacketMs = millis();
}

void setup() {
  pinMode(LASER_PIN, OUTPUT);
  digitalWrite(LASER_PIN, LOW);
  panServo.attach(PAN_PIN);
  tiltServo.attach(TILT_PIN);
  panServo.write(HOME_PAN);
  tiltServo.write(HOME_TILT);
  Serial.begin(115200);
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputIndex > 0) {
        inputLine[inputIndex] = '\0';
        int p, t, l;
        if (sscanf(inputLine, "P%d,T%d,L%d", &p, &t, &l) == 3) applyCommand(p, t, l);
        else setLaser(0);
        inputIndex = 0;
      }
    } else if (inputIndex < sizeof(inputLine) - 1) {
      inputLine[inputIndex++] = c;
    } else {
      inputIndex = 0;
      setLaser(0);
    }
  }
  // Fail-safe: laser off if the computer stops talking
  if (currentLaser == 1 && millis() - lastValidPacketMs > SERIAL_TIMEOUT_MS) setLaser(0);
}
