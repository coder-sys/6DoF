// arduino_pca9685_6dof_serial_smooth_FIXED.ino
// Smooth motion + anti-freeze serial handling.
// Fix: serial flood/partial-line protection so servo updates cannot get starved.
//
// Serial protocol:
// "<angle>"  -> CH5 gripper
// "R<angle>" -> CH4 roll
// "P<angle>" -> CH3 pitch
// "B<angle>" -> CH0 base (INVERTED)
// "E<angle>" -> CH2 elbow (combined elbow+shoulder from Python)
// "D<angle>" -> CH1 depth

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm(0x40);

#define SERVO_MIN 110
#define SERVO_MAX 500

static inline int clampi(int v, int lo, int hi) { return (v < lo) ? lo : (v > hi) ? hi : v; }
static inline float clampf(float v, float lo, float hi) { return (v < lo) ? lo : (v > hi) ? hi : v; }

uint16_t angleToPulse(float angle) {
  angle = clampf(angle, 0.0f, 180.0f);
  return (uint16_t)(SERVO_MIN + (angle / 180.0f) * (SERVO_MAX - SERVO_MIN));
}

static const uint8_t CH_BASE = 0;
static const uint8_t CH_DEPTH = 1;
static const uint8_t CH_ELBOW = 2;
static const uint8_t CH_PITCH = 3;
static const uint8_t CH_ROLL = 4;
static const uint8_t CH_GRIP = 5;

int MIN_ANG[16];
int MAX_ANG[16];
bool INV[16];
float SPEED_DPS[16];
float TGT_EMA[16];

float curAng[16];
float tgtAng[16];
float rawTgt[16];

static const uint16_t UPDATE_MS = 10;
static unsigned long lastTick = 0;

static inline void applyServoRaw(uint8_t ch, float angle) {
  angle = clampf(angle, (float)MIN_ANG[ch], (float)MAX_ANG[ch]);
  float out = INV[ch] ? (180.0f - angle) : angle;
  pwm.setPWM(ch, 0, angleToPulse(out));
}

static inline void setRawTarget(uint8_t ch, int angle) {
  angle = clampi(angle, 0, 180);
  angle = clampi(angle, MIN_ANG[ch], MAX_ANG[ch]);
  rawTgt[ch] = (float)angle;
}

void initLimits() {
  for (int i = 0; i < 16; i++) {
    MIN_ANG[i] = 0;
    MAX_ANG[i] = 180;
    INV[i] = false;
    SPEED_DPS[i] = 90.0f;
    TGT_EMA[i] = 0.40f;
  }

  MIN_ANG[CH_GRIP] = 10; MAX_ANG[CH_GRIP] = 170;
  MIN_ANG[CH_DEPTH] = 20; MAX_ANG[CH_DEPTH] = 160;
  MIN_ANG[CH_ELBOW] = 20; MAX_ANG[CH_ELBOW] = 160;

  INV[CH_BASE] = true;

  SPEED_DPS[CH_BASE] = 70.0f;
  SPEED_DPS[CH_ELBOW] = 65.0f;
  SPEED_DPS[CH_DEPTH] = 80.0f;
  SPEED_DPS[CH_PITCH] = 110.0f;
  SPEED_DPS[CH_ROLL] = 110.0f;
  SPEED_DPS[CH_GRIP] = 180.0f;

  TGT_EMA[CH_BASE] = 0.30f;
  TGT_EMA[CH_ELBOW] = 0.25f;
  TGT_EMA[CH_DEPTH] = 0.30f;
  TGT_EMA[CH_PITCH] = 0.45f;
  TGT_EMA[CH_ROLL] = 0.45f;
  TGT_EMA[CH_GRIP] = 0.85f;
}

static char lineBuf[32];
static uint8_t pos = 0;
static unsigned long lastSerialByteMs = 0;
static const uint8_t MAX_SERIAL_CHARS_PER_LOOP = 48;
static const uint16_t PARTIAL_LINE_TIMEOUT_MS = 80;

static void handleLine(char* s) {
  while (*s == ' ' || *s == '\t') s++;
  if (*s == '\0') return;

  char prefix = 0;
  if (*s == 'R' || *s == 'P' || *s == 'B' || *s == 'E' || *s == 'D') {
    prefix = *s;
    s++;
  }
  int v = atoi(s);
  v = clampi(v, 0, 180);

  switch (prefix) {
    case 'R': setRawTarget(CH_ROLL, v); break;
    case 'P': setRawTarget(CH_PITCH, v); break;
    case 'B': setRawTarget(CH_BASE, v); break;
    case 'E': setRawTarget(CH_ELBOW, v); break;
    case 'D': setRawTarget(CH_DEPTH, v); break;
    default: setRawTarget(CH_GRIP, v); break;
  }
}

void updateSmooth() {
  unsigned long now = millis();
  if ((unsigned long)(now - lastTick) < UPDATE_MS) return;
  float dt = (now - lastTick) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  lastTick = now;

  const uint8_t used[] = { CH_BASE, CH_DEPTH, CH_ELBOW, CH_PITCH, CH_ROLL, CH_GRIP };

  for (uint8_t i = 0; i < sizeof(used); i++) {
    uint8_t ch = used[i];

    float a = TGT_EMA[ch];
    tgtAng[ch] = a * rawTgt[ch] + (1.0f - a) * tgtAng[ch];

    float diff = tgtAng[ch] - curAng[ch];
    float maxStep = SPEED_DPS[ch] * dt;
    if (diff > maxStep) diff = maxStep;
    if (diff < -maxStep) diff = -maxStep;
    curAng[ch] += diff;

    curAng[ch] = clampf(curAng[ch], (float)MIN_ANG[ch], (float)MAX_ANG[ch]);
    applyServoRaw(ch, curAng[ch]);
  }
}

void setStartAngles(int aBase, int aDepth, int aElbow, int aPitch, int aRoll, int aGrip) {
  curAng[CH_BASE] = tgtAng[CH_BASE] = rawTgt[CH_BASE] = clampi(aBase, MIN_ANG[CH_BASE], MAX_ANG[CH_BASE]);
  curAng[CH_DEPTH] = tgtAng[CH_DEPTH] = rawTgt[CH_DEPTH] = clampi(aDepth, MIN_ANG[CH_DEPTH], MAX_ANG[CH_DEPTH]);
  curAng[CH_ELBOW] = tgtAng[CH_ELBOW] = rawTgt[CH_ELBOW] = clampi(aElbow, MIN_ANG[CH_ELBOW], MAX_ANG[CH_ELBOW]);
  curAng[CH_PITCH] = tgtAng[CH_PITCH] = rawTgt[CH_PITCH] = clampi(aPitch, MIN_ANG[CH_PITCH], MAX_ANG[CH_PITCH]);
  curAng[CH_ROLL] = tgtAng[CH_ROLL] = rawTgt[CH_ROLL] = clampi(aRoll, MIN_ANG[CH_ROLL], MAX_ANG[CH_ROLL]);
  curAng[CH_GRIP] = tgtAng[CH_GRIP] = rawTgt[CH_GRIP] = clampi(aGrip, MIN_ANG[CH_GRIP], MAX_ANG[CH_GRIP]);

  applyServoRaw(CH_BASE, curAng[CH_BASE]);
  applyServoRaw(CH_DEPTH, curAng[CH_DEPTH]);
  applyServoRaw(CH_ELBOW, curAng[CH_ELBOW]);
  applyServoRaw(CH_PITCH, curAng[CH_PITCH]);
  applyServoRaw(CH_ROLL, curAng[CH_ROLL]);
  applyServoRaw(CH_GRIP, curAng[CH_GRIP]);
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin();
  Wire.setClock(400000);

  pwm.begin();
  pwm.setPWMFreq(50);
  delay(150);

  initLimits();
  setStartAngles(90, 90, 90, 90, 90, 90);

  Serial.println(F("READY (mimicry v3: combined CH2)"));
}

void loop() {
  uint8_t charsRead = 0;
  while (Serial.available() > 0 && charsRead < MAX_SERIAL_CHARS_PER_LOOP) {
    char c = (char)Serial.read();
    charsRead++;
    lastSerialByteMs = millis();

    if (c == '\r') continue;

    if (c == '\n') {
      lineBuf[pos] = '\0';
      handleLine(lineBuf);
      pos = 0;
      continue;
    }

    if (pos < sizeof(lineBuf) - 1) {
      lineBuf[pos++] = c;
    } else {
      pos = 0;
    }
  }

  if (pos > 0 && (unsigned long)(millis() - lastSerialByteMs) > PARTIAL_LINE_TIMEOUT_MS) {
    pos = 0;
  }

  updateSmooth();
}
