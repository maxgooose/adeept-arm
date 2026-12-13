/*
  arm_firmware.ino - USB serial servo controller for the Adeept 5-DOF robotic arm (ADA031)

  Upload as "Arduino Uno". Needs only the Servo library that comes with the Arduino IDE.
  The same build runs on both Adeept boards, because the PC says which pins to use:

    Arm Drive Board V3.0   (micro-USB)   servo pins  9  6  5  3 11
    Control Board V4.0     (USB-C)       servo pins 10  9  8  7  6

  Joint order everywhere: 1 base, 2 shoulder, 3 elbow, 4 wrist, 5 gripper.
  Nothing moves until the PC has sent PINS and then ATT.

  Serial: 115200 baud. One command per line, one reply line per command.
  A reply starts with "OK" or "ERR". Angles are degrees, decimals allowed.

    ID                         -> OK ID ARMPY <version>
    PINS p1 p2 p3 p4 p5        -> OK PINS ...          choose the servo pins (only while detached)
    PINS                       -> OK PINS ...          show them (zeros = not chosen yet)
    LIM j lo hi                -> OK LIM j lo hi       limit joint j (1-5) to lo..hi degrees
    LIM                        -> OK LIM lo1 hi1 ... lo5 hi5
    ATT a1 a2 a3 a4 a5         -> OK ATT a1..a5        power the servos at this pose (they jump to it)
    DET                        -> OK DET               stop driving the servos (arm goes limp)
    MOVE a1 a2 a3 a4 a5 [ms]   -> OK MOVE ms a1..a5    smooth move, all joints arrive together
    LINE a1 a2 a3 a4 a5 [ms]   -> OK LINE ms a1..a5    same at constant speed (for jogging)
                                                      "-" in place of an angle keeps that joint
    Q                          -> OK Q att mov a1..a5  attached?, moving?, current angles
    STOP                       -> OK STOP a1..a5       freeze where it is
    SPD [cap [default]]        -> OK SPD cap default   speed cap and default speed, degrees/second
    POT                        -> OK POT v v v v v     the five knobs (A0 A1 A2 A3 A6), 0-1023
    BAT                        -> OK BAT v             raw A7 (battery divider on the V4.0 board)
    BTN                        -> OK BTN 0|1           the board's button on D4, 1 = pressed
*/

#include <Arduino.h>
#include <Servo.h>

#define FW_VERSION  1
#define NJ          5
#define BAUD        115200UL
#define TICK_MS     20        // servo refresh period
#define LINE_LEN    72
#define MAX_ARGS    8         // command + 5 angles + time, plus one spare to catch extras
#define PIN_LED     13
#define PIN_BUTTON  4
#define PIN_BATTERY A7
#define US_AT_0     544.0f    // same pulse range as Servo.write(0..180), so 90 means what
#define US_AT_180   2400.0f   // it means in Adeept's own sketches
#define ATTACH_GAP_MS 120     // servos are switched on one at a time to spread the current surge

static Servo servo[NJ];
static const uint8_t potPin[NJ] = {A0, A1, A2, A3, A6};

static uint8_t pin[NJ] = {0, 0, 0, 0, 0};
static bool pinsSet = false;
static bool attached = false;

static float limLo[NJ] = {0, 0, 0, 0, 0};
static float limHi[NJ] = {180, 180, 180, 180, 180};

static float cur[NJ] = {90, 90, 90, 90, 90};   // angle each servo is being told right now
static float from[NJ] = {90, 90, 90, 90, 90};
static float to[NJ] = {90, 90, 90, 90, 90};    // equals cur whenever nothing is moving
static bool moving = false;
static bool easing = true;
static unsigned long moveStart = 0;
static unsigned long moveDur = 0;
static unsigned long lastTick = 0;

static float speedCap = 240.0f;   // degrees/second, no joint is ever commanded faster
static float speedDef = 60.0f;    // degrees/second, used when a move gives no time

static char line[LINE_LEN];
static uint8_t lineLen = 0;
static bool lineOverflow = false;

// ---------------------------------------------------------------- helpers

static float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static int degToUs(float deg) {
  return (int)(US_AT_0 + deg * ((US_AT_180 - US_AT_0) / 180.0f) + 0.5f);
}

static void writeServos() {
  if (!attached) return;
  for (uint8_t i = 0; i < NJ; i++) servo[i].writeMicroseconds(degToUs(cur[i]));
}

static bool parseNum(const char *s, float &out) {
  char *end;
  double v = strtod(s, &end);
  if (end == s || *end != '\0') return false;
  if (!(v > -100000.0 && v < 100000.0)) return false;   // also rejects nan and inf
  out = (float)v;
  return true;
}

static void err(const __FlashStringHelper *msg) {
  Serial.print(F("ERR "));
  Serial.println(msg);
}

static void printPose(const float *a) {
  for (uint8_t i = 0; i < NJ; i++) {
    Serial.print(' ');
    Serial.print(a[i], 1);
  }
}

static bool pinAllowed(long p) {
  // The servo headers of both boards, nothing else (never serial, I2C, button or LED pins).
  return p == 3 || p == 5 || p == 6 || p == 7 || p == 8 || p == 9 || p == 10 || p == 11;
}

// ---------------------------------------------------------------- motion

static unsigned long startMove(const float *target, long ms, bool ease) {
  float maxDelta = 0;
  for (uint8_t i = 0; i < NJ; i++) {
    from[i] = cur[i];
    to[i] = target[i];
    float d = fabs(to[i] - from[i]);
    if (d > maxDelta) maxDelta = d;
  }
  // An eased move peaks at 1.5x its average speed, so it needs 1.5x the time to stay under the cap.
  float peak = ease ? 1.5f : 1.0f;
  unsigned long minDur = (unsigned long)(maxDelta * peak * 1000.0f / speedCap + 0.5f);
  unsigned long dur = (ms < 0) ? (unsigned long)(maxDelta * 1000.0f / speedDef + 0.5f)
                               : (unsigned long)ms;
  if (dur < minDur) dur = minDur;
  easing = ease;
  moveDur = dur;
  moveStart = millis();
  if (dur == 0) {
    for (uint8_t i = 0; i < NJ; i++) cur[i] = to[i];
    moving = false;
    writeServos();
  } else {
    moving = true;
  }
  return dur;
}

static void tick() {
  unsigned long now = millis();
  if (now - lastTick < TICK_MS) return;
  lastTick = now;

  if (moving) {
    unsigned long elapsed = now - moveStart;
    if (elapsed >= moveDur) {
      for (uint8_t i = 0; i < NJ; i++) cur[i] = to[i];
      moving = false;
    } else {
      float u = (float)elapsed / (float)moveDur;
      if (easing) u = u * u * (3.0f - 2.0f * u);
      for (uint8_t i = 0; i < NJ; i++) cur[i] = from[i] + (to[i] - from[i]) * u;
    }
    writeServos();
  }

  // LED: slow blink = waiting for the PC, steady = servos powered, fast blink = moving.
  bool on;
  if (!attached) on = (now / 500) & 1;
  else if (moving) on = (now / 100) & 1;
  else on = true;
  digitalWrite(PIN_LED, on ? HIGH : LOW);
}

// ---------------------------------------------------------------- commands

static void cmdPins(char **argv, uint8_t argc) {
  if (argc == NJ + 1) {
    if (attached) { err(F("detach first")); return; }
    uint8_t p[NJ];
    for (uint8_t i = 0; i < NJ; i++) {
      float v;
      if (!parseNum(argv[i + 1], v) || v != (long)v || !pinAllowed((long)v)) {
        err(F("pin not allowed"));
        return;
      }
      p[i] = (uint8_t)v;
      for (uint8_t k = 0; k < i; k++) {
        if (p[k] == p[i]) { err(F("pin used twice")); return; }
      }
    }
    for (uint8_t i = 0; i < NJ; i++) pin[i] = p[i];
    pinsSet = true;
  } else if (argc != 1) {
    err(F("PINS needs 5 pins"));
    return;
  }
  Serial.print(F("OK PINS"));
  for (uint8_t i = 0; i < NJ; i++) {
    Serial.print(' ');
    Serial.print(pin[i]);
  }
  Serial.println();
}

static void cmdLim(char **argv, uint8_t argc) {
  if (argc == 1) {
    Serial.print(F("OK LIM"));
    for (uint8_t i = 0; i < NJ; i++) {
      Serial.print(' ');
      Serial.print(limLo[i], 1);
      Serial.print(' ');
      Serial.print(limHi[i], 1);
    }
    Serial.println();
    return;
  }
  float j, lo, hi;
  if (argc != 4 || !parseNum(argv[1], j) || !parseNum(argv[2], lo) || !parseNum(argv[3], hi)) {
    err(F("LIM needs joint lo hi"));
    return;
  }
  if (j != (long)j || j < 1 || j > NJ) { err(F("joint is 1-5")); return; }
  if (lo < 0 || hi > 180 || lo >= hi) { err(F("need 0 <= lo < hi <= 180")); return; }
  uint8_t i = (uint8_t)j - 1;
  limLo[i] = lo;
  limHi[i] = hi;
  Serial.print(F("OK LIM "));
  Serial.print(i + 1);
  Serial.print(' ');
  Serial.print(lo, 1);
  Serial.print(' ');
  Serial.println(hi, 1);
}

static void cmdAttach(char **argv, uint8_t argc) {
  if (!pinsSet) { err(F("send PINS first")); return; }
  if (attached) { err(F("already attached")); return; }
  if (argc != NJ + 1) { err(F("ATT needs 5 angles")); return; }
  float a[NJ];
  for (uint8_t i = 0; i < NJ; i++) {
    if (!parseNum(argv[i + 1], a[i])) { err(F("bad number")); return; }
    a[i] = clampf(a[i], limLo[i], limHi[i]);
  }
  for (uint8_t i = 0; i < NJ; i++) {
    cur[i] = from[i] = to[i] = a[i];
    // Pulse width is set before the pin is switched on, so the first pulse is already right.
    servo[i].writeMicroseconds(degToUs(cur[i]));
    servo[i].attach(pin[i]);
    if (i + 1 < NJ) delay(ATTACH_GAP_MS);
  }
  attached = true;
  moving = false;
  Serial.print(F("OK ATT"));
  printPose(cur);
  Serial.println();
}

static void cmdDetach() {
  for (uint8_t i = 0; i < NJ; i++) {
    if (servo[i].attached()) servo[i].detach();
    to[i] = cur[i];
  }
  attached = false;
  moving = false;
  Serial.println(F("OK DET"));
}

static void cmdMove(char **argv, uint8_t argc, bool ease) {
  if (!attached) { err(F("not attached")); return; }
  if (argc != NJ + 1 && argc != NJ + 2) { err(F("needs 5 angles and optional ms")); return; }
  float target[NJ];
  for (uint8_t i = 0; i < NJ; i++) {
    if (argv[i + 1][0] == '-' && argv[i + 1][1] == '\0') {
      target[i] = to[i];                       // keep this joint where it is (or is heading)
    } else {
      float v;
      if (!parseNum(argv[i + 1], v)) { err(F("bad number")); return; }
      target[i] = clampf(v, limLo[i], limHi[i]);
    }
  }
  long ms = -1;
  if (argc == NJ + 2) {
    float v;
    if (!parseNum(argv[NJ + 1], v) || v < 0 || v > 600000.0f) { err(F("bad time")); return; }
    ms = (long)v;
  }
  unsigned long dur = startMove(target, ms, ease);
  Serial.print(ease ? F("OK MOVE ") : F("OK LINE "));
  Serial.print(dur);
  printPose(to);
  Serial.println();
}

static void cmdStop() {
  for (uint8_t i = 0; i < NJ; i++) to[i] = cur[i];
  moving = false;
  Serial.print(F("OK STOP"));
  printPose(cur);
  Serial.println();
}

static void cmdSpeed(char **argv, uint8_t argc) {
  if (argc > 3) { err(F("SPD takes cap and default")); return; }
  float cap = speedCap, def = speedDef;
  if (argc >= 2 && (!parseNum(argv[1], cap) || cap < 10 || cap > 720)) {
    err(F("cap is 10-720"));
    return;
  }
  if (argc == 3 && (!parseNum(argv[2], def) || def < 1)) {
    err(F("default must be >= 1"));
    return;
  }
  if (def > cap) def = cap;
  speedCap = cap;
  speedDef = def;
  Serial.print(F("OK SPD "));
  Serial.print(speedCap, 1);
  Serial.print(' ');
  Serial.println(speedDef, 1);
}

static void handleLine(char *s) {
  char *argv[MAX_ARGS];
  uint8_t argc = 0;
  bool tooMany = false;
  for (char *t = strtok(s, " ,\t"); t != NULL; t = strtok(NULL, " ,\t")) {
    if (argc < MAX_ARGS) argv[argc++] = t;
    else tooMany = true;
  }
  if (argc == 0) return;
  if (tooMany) { err(F("too many values")); return; }
  for (char *p = argv[0]; *p; p++) *p = (char)toupper((unsigned char)*p);
  const char *c = argv[0];

  if (!strcmp(c, "ID")) {
    Serial.print(F("OK ID ARMPY "));
    Serial.println(FW_VERSION);
  } else if (!strcmp(c, "Q")) {
    Serial.print(F("OK Q "));
    Serial.print(attached ? 1 : 0);
    Serial.print(' ');
    Serial.print(moving ? 1 : 0);
    printPose(cur);
    Serial.println();
  } else if (!strcmp(c, "MOVE")) {
    cmdMove(argv, argc, true);
  } else if (!strcmp(c, "LINE")) {
    cmdMove(argv, argc, false);
  } else if (!strcmp(c, "STOP")) {
    cmdStop();
  } else if (!strcmp(c, "PINS")) {
    cmdPins(argv, argc);
  } else if (!strcmp(c, "LIM")) {
    cmdLim(argv, argc);
  } else if (!strcmp(c, "ATT")) {
    cmdAttach(argv, argc);
  } else if (!strcmp(c, "DET")) {
    cmdDetach();
  } else if (!strcmp(c, "SPD")) {
    cmdSpeed(argv, argc);
  } else if (!strcmp(c, "POT")) {
    Serial.print(F("OK POT"));
    for (uint8_t i = 0; i < NJ; i++) {
      Serial.print(' ');
      Serial.print(analogRead(potPin[i]));
    }
    Serial.println();
  } else if (!strcmp(c, "BAT")) {
    Serial.print(F("OK BAT "));
    Serial.println(analogRead(PIN_BATTERY));
  } else if (!strcmp(c, "BTN")) {
    Serial.print(F("OK BTN "));
    Serial.println(digitalRead(PIN_BUTTON) == LOW ? 1 : 0);
  } else {
    err(F("unknown command"));
  }
}

static void pollSerial() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (lineOverflow) {
        err(F("line too long"));
      } else if (lineLen > 0) {
        line[lineLen] = '\0';
        handleLine(line);
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < LINE_LEN - 1) {
      line[lineLen++] = ch;
    } else {
      lineOverflow = true;
    }
  }
}

// ---------------------------------------------------------------- arduino entry points

void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  Serial.begin(BAUD);
  Serial.print(F("READY ARMPY "));
  Serial.println(FW_VERSION);
}

void loop() {
  pollSerial();
  tick();
}
