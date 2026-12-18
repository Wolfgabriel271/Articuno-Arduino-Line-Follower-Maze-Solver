/*
  ARTICUNO - LEVEL 3 : LONG MAZE (many dead ends, T/cross junctions)
  Arduino Uno + L298N + 6 IR sensors A0..A5, button D2.   LEVEL is locked to 3.

  HOW IT WORKS
  1) Auto-calibration on the first button press (robot wiggles on the START line).
  2) PID line following between junctions.
  3) At every junction a fixed rule set decides (left-hand rule):
         Left open?  -> turn LEFT 90
         else Straight open? -> go STRAIGHT
         else Right open?    -> turn RIGHT 90
         else (dead end)     -> U-TURN 180
  4) STACK (path memory, 64 moves): every move (L,S,R,B) is pushed. When the top
     three entries are  x B y  they are replaced by one move (dead-end removal),
     so the stack ends up holding the dead-end-free route to the Finish Node.
  5) RUN 1 = explore (left-hand + stack).  RUN 2 = replay the stack.
     Carry the robot back to START and press the button again for run 2.
     Do NOT press the Arduino RESET button between runs (it erases the path).

  NOTE: the left-hand rule can circle in mazes with closed loops. On the printed
  Level 3 track the start and finish are both on the outside, so it works.
  Serial Monitor (115200) prints every junction decision and the final stack.
*/

// ====================== USER SETTINGS ======================
const byte LEVEL = 3;                 // locked for this file
const bool TURN_TEST_MODE = false;    // true: press button = 90/180/360 turn test only
const bool USE_AUTO_CAL   = false;     // auto sensor calibration on the first press

// ---------- PINS ----------
const byte BUTTON_PIN = 2;
const byte IN1 = 8, IN2 = 7, IN3 = 6, IN4 = 5, ENA = 9, ENB = 10;
const byte IR_PINS[6] = {A0, A1, A2, A3, A4, A5};

// ---------- SENSORS ----------
const bool BLACK_IS_HIGH = true;      // black line gives the HIGHER analog value
const int  DEFAULT_WHITE = 100;       // used if auto calibration is off / fails
const int  DEFAULT_BLACK = 900;
const float LOST_EPS = 0.10;          // total blackness below this = line lost

// ---------- SPEEDS (0..255) ----------
const int BASE_SPEED = (LEVEL == 1) ? 135 : 115;  // PID straight speed
const int MIN_SPEED  = 70;            // slowest speed inside tight curves
const int TURN_SPEED = 105;           // pivot speed (junction turns)
const int INCH_SPEED = 100;           // creep speed at junctions
const int LOST_PIVOT_SPEED = 120;     // pivot used to re-find a line lost on a curve

// ---------- PID (tune these) ----------
const float KP = 22.0;                // raise = tighter pull to the line
const float KI = 0.01;                // tiny, removes constant drift
const float KD = 205.0;               // raise = calmer, less wobble
const float D_FILTER = 0.35;          // 0..1, lower = smoother D
const float I_MAX = 2500.0;           // anti-windup limit of the integral
const float CURVE_SLOW = 16.0;        // speed removed per unit of |error|
const unsigned long PID_INTERVAL_MS = 5;
const float WEIGHTS[6] = {-5, -3, -1, 1, 3, 5};

// ---------- TIMING (CALIBRATE) ----------
const unsigned long TURN_90_MS      = 300;   // timed 90 deg pivot (use TURN_TEST_MODE)
const unsigned long INCH_MS         = 180;   // roll so the axle reaches the junction centre
const unsigned long PROBE_MS        = 120;   // roll past the crossbar to look ahead, then back up
const unsigned long DEAD_END_MS     = 60;    // no line this long (going straight) = dead end
const unsigned long RECOVER_MAX_MS  = 350;   // max pivot to re-find a line lost on a curve
const unsigned long COOLDOWN_MS     = 250;   // ignore junctions right after a manoeuvre
const unsigned long FINISH_CONFIRM_MS = 40;  // level 1: all-black time to accept Stop Node
const unsigned long FINISH_BRAKE_MS   = 25;  // short reverse pulse so it stops at once (0 = no brake)
const unsigned long NOLINE_TIMEOUT_MS = 3000;// max creep while looking for the first line
const unsigned long RUN_TIMEOUT_MS  = 175000;// stop before the 180 s limit
const unsigned long START_DELAY_MS  = 0;
const byte JUNCTION_MIN_BLACK       = 4;     // sensors black at once = junction
const byte JUNCTION_CONFIRM_READS   = 2;     // must be seen on 2 reads in a row
const float RECOVER_ERR             = 2.5;   // |last error| above this = line left on a curve
const unsigned long DROPOUT_MS       = 50;    // shorter loss than this = glare flicker, keep going
const unsigned long SEARCH_MAX_MS    = 3000;  // Level 1: give up searching after this
const unsigned long SEARCH_SWAP_MS   = 350;   // sweep left/right every this long when side unknown

// ====================== STATE ======================
int   rawVal[6];
float whiteRef[6], blackRef[6], blackness[6];
bool  sensorBlack[6];
bool  calibrated = false, running = false, mapped = false, replayMode = false;
bool  lineSeen = false;
unsigned long runStart = 0, ignoreUntil = 0, lostSince = 0, allBlackSince = 0, lastDebugMs = 0;
byte  jConfirm = 0;

// PID state
float lastError = 0, integral = 0, dFilt = 0;
unsigned long lastPidMs = 0;
int lastLeftCmd = BASE_SPEED, lastRightCmd = BASE_SPEED;

// STACK (path memory)
char stackPath[64];
byte sp = 0;
byte replayIdx = 0;

// ====================== MOTORS ======================
int clampSpeed(int v) { if (v > 255) return 255; if (v < -255) return -255; return v; }
void setOneMotor(byte a, byte b, byte pwm, int v) {
  v = clampSpeed(v);
  if (v > 0)      { digitalWrite(a, HIGH); digitalWrite(b, LOW);  analogWrite(pwm, v); }
  else if (v < 0) { digitalWrite(a, LOW);  digitalWrite(b, HIGH); analogWrite(pwm, -v); }
  else            { digitalWrite(a, LOW);  digitalWrite(b, LOW);  analogWrite(pwm, 0); }
}

const float LEFT_TRIM  = 1.00;   // e.g. 0.95 if the left motor is stronger
const float RIGHT_TRIM = 1.00;   // e.g. 0.95 if the right motor is stronger
void setMotors(int l, int r) {
  setOneMotor(IN1, IN2, ENA, (int)(l * LEFT_TRIM));
  setOneMotor(IN3, IN4, ENB, (int)(r * RIGHT_TRIM));
}
void stopMotors() { setMotors(0, 0); }

// ====================== SENSORS ======================
// Glare-tolerant: 2 samples averaged + hysteresis (Schmitt trigger)
const float BLACK_ON  = 0.55;   // becomes black above this
const float BLACK_OFF = 0.35;   // becomes white below this (in between = keep old state)
byte readSensors() {
  byte c = 0;
  for (byte i = 0; i < 6; i++) {
    int a = analogRead(IR_PINS[i]);
    int b2 = analogRead(IR_PINS[i]);
    rawVal[i] = (a + b2) / 2;
    float b = ((float)rawVal[i] - whiteRef[i]) / (blackRef[i] - whiteRef[i]);
    if (b < 0) b = 0; if (b > 1) b = 1;
    blackness[i] = b;
    if (b >= BLACK_ON) sensorBlack[i] = true;
    else if (b <= BLACK_OFF) sensorBlack[i] = false;
    if (sensorBlack[i]) c++;
  }
  return c;
}
bool centerBlack() { return sensorBlack[2] || sensorBlack[3]; }

void setDefaultRefs() {
  for (byte i = 0; i < 6; i++) {
    if (BLACK_IS_HIGH) { whiteRef[i] = DEFAULT_WHITE; blackRef[i] = DEFAULT_BLACK; }
    else               { whiteRef[i] = DEFAULT_BLACK; blackRef[i] = DEFAULT_WHITE; }
  }
}

// ====================== TURNS ======================
void timedPivot(int dir, unsigned long ms) {
  if (dir < 0) setMotors(-TURN_SPEED, TURN_SPEED); else setMotors(TURN_SPEED, -TURN_SPEED);
  delay(ms);
  stopMotors();
}

void resetPid() {
  lastError = 0; integral = 0; dFilt = 0; lastPidMs = millis();
  lastLeftCmd = BASE_SPEED; lastRightCmd = BASE_SPEED; lostSince = 0;
}

void afterManeuver() {
  readSensors();
  resetPid();
  ignoreUntil = millis() + COOLDOWN_MS;
  jConfirm = 0;
}

// Spin until the centre sensors find a line after having left the old one.
// Keeps searching up to ~1.25 full turns (360 deg+) before it gives up.
bool spinToLine(int dir, int angleDeg) {
  unsigned long minMs = (TURN_90_MS * (unsigned long)angleDeg / 90UL) * 35UL / 100UL;
  unsigned long maxMs = TURN_90_MS * 5UL;
  unsigned long t0 = millis();
  bool leftOld = false;
  if (dir < 0) setMotors(-TURN_SPEED, TURN_SPEED); else setMotors(TURN_SPEED, -TURN_SPEED);
  while (millis() - t0 < maxMs) {
    readSensors();
    bool cb = centerBlack();
    if (!cb) leftOld = true;
    if (leftOld && cb && (millis() - t0 >= minMs)) { stopMotors(); delay(60); return true; }
  }
  stopMotors();
  return false;
}

void failSafe(const char *why) {
  stopMotors();
  Serial.print("STOPPED: "); Serial.println(why);
  running = false;
}

// ====================== STACK (path memory) ======================
void reduceStack() {
  // x B y  ->  one move   (dead-end removal)
  while (sp >= 3 && stackPath[sp - 2] == 'B') {
    char a = stackPath[sp - 3], c = stackPath[sp - 1], r = 0;
    if      (a == 'L' && c == 'L') r = 'S';
    else if (a == 'L' && c == 'S') r = 'R';
    else if (a == 'L' && c == 'R') r = 'B';
    else if (a == 'S' && c == 'L') r = 'R';
    else if (a == 'S' && c == 'S') r = 'B';
    else if (a == 'R' && c == 'L') r = 'B';
    else break;
    sp -= 3;
    stackPath[sp++] = r;
  }
}
void pushMove(char m) {
  if (sp < 63) { stackPath[sp++] = m; reduceStack(); }
}
void printStack() {
  Serial.print("Path stack: ");
  for (byte i = 0; i < sp; i++) Serial.print(stackPath[i]);
  Serial.println();
}

// ====================== PID LINE FOLLOWING ======================
void followLinePID() {
  float total = 0, sum = 0;
  for (byte i = 0; i < 6; i++) { total += blackness[i]; sum += WEIGHTS[i] * blackness[i]; }
  float error = sum / total;                       // negative = line on the left

  unsigned long now = millis();
  float dt = (float)(now - lastPidMs);
  if (dt >= PID_INTERVAL_MS) {
    if (error * lastError < 0) integral = 0;       // crossed the line: reset I
    integral += error * dt;
    if (integral >  I_MAX) integral =  I_MAX;
    if (integral < -I_MAX) integral = -I_MAX;
    float dRaw = (error - lastError) / dt;
    dFilt = D_FILTER * dRaw + (1.0 - D_FILTER) * dFilt;
    float corr = KP * error + KI * integral + KD * dFilt;
    if (corr >  200) corr =  200;
    if (corr < -200) corr = -200;

    float ae = error < 0 ? -error : error;
    int v = BASE_SPEED - (int)(CURVE_SLOW * ae);   // slow down in curves
    if (v < MIN_SPEED) v = MIN_SPEED;
    int l = v + (int)corr, r = v - (int)corr;
    if (l < 0) l = 0; if (l > 255) l = 255;
    if (r < 0) r = 0; if (r > 255) r = 255;
    lastLeftCmd = l; lastRightCmd = r;
    lastError = error;
    lastPidMs = now;
  }
  setMotors(lastLeftCmd, lastRightCmd);
}

// ====================== FINISH / DEAD END / JUNCTION ======================
void finishRun() {
  if (FINISH_BRAKE_MS > 0) { setMotors(-120, -120); delay(FINISH_BRAKE_MS); }  // brake pulse
  stopMotors();                                    // stop immediately
  Serial.print("FINISH - run time (s): ");
  Serial.println((millis() - runStart) / 1000.0);
  if (LEVEL != 1 && !replayMode) { mapped = true; printStack(); }
  running = false;                                 // stays stopped (>2 s) until next press
}

char leftHandChoice(bool l, bool s, bool r) {
  if (l) return 'L';
  if (s) return 'S';
  if (r) return 'R';
  return 'B';
}

void handleDeadEnd() {
  stopMotors(); delay(30);
  Serial.println("Dead end -> U-turn 180");
  if (!replayMode) pushMove('B');
  if (!spinToLine(-1, 180)) { failSafe("U-turn: line not found in 360 search"); return; }
  afterManeuver();
}

void handleJunction() {
  // 1) roll to the junction centre, remembering which sides had a line
  bool leftSeen = sensorBlack[0], rightSeen = sensorBlack[5];
  setMotors(INCH_SPEED, INCH_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < INCH_MS) {
    readSensors();
    if (sensorBlack[0]) leftSeen = true;
    if (sensorBlack[5]) rightSeen = true;
  }
  stopMotors(); delay(30);

  // 2) probe past the crossbar: centre black = a real line straight ahead
  setMotors(INCH_SPEED, INCH_SPEED);
  delay(PROBE_MS);
  stopMotors(); delay(30);
  byte c1 = readSensors();
  bool straight = centerBlack();
  delay(20);
  byte c2 = readSensors();
  bool finish = (c1 >= 5 && c2 >= 5);
  if (!finish) {
    setMotors(-INCH_SPEED, -INCH_SPEED);           // back to the junction centre
    delay(PROBE_MS);
    stopMotors(); delay(30);
  }
  if (finish) { finishRun(); return; }

  // false alarm (a curve): nothing on the sides -> not a junction, no stack entry
  if (!leftSeen && !rightSeen && straight) {
    Serial.println("(false junction ignored)");
    afterManeuver();
    return;
  }

  // 3) decide
  char m = leftHandChoice(leftSeen, straight, rightSeen);
  bool fromReplay = false;
  if (replayMode && replayIdx < sp) {
    char pm = stackPath[replayIdx];
    bool feasible = (pm == 'L' && leftSeen) || (pm == 'S' && straight) || (pm == 'R' && rightSeen);
    if (feasible) { m = pm; replayIdx++; fromReplay = true; }
    else Serial.println("WARNING: stored move impossible here, using left-hand rule");
  }
  if (!replayMode) pushMove(m);                    // exploring: remember the move

  Serial.print("Junction L="); Serial.print(leftSeen); Serial.print(" S="); Serial.print(straight);
  Serial.print(" R="); Serial.print(rightSeen); Serial.print(" -> "); Serial.print(m);
  Serial.println(fromReplay ? "  (replay)" : "");

  bool ok = true;
  if (m == 'L')      ok = spinToLine(-1, 90);
  else if (m == 'R') ok = spinToLine(+1, 90);
  else if (m == 'B') ok = spinToLine(-1, 180);
  if (!ok) { failSafe("junction turn: line not found in 360 search"); return; }
  afterManeuver();
}

// ====================== CALIBRATION / TESTS ======================
void sweepSample(int dir, unsigned long ms, int *lo, int *hi) {
  if (dir < 0) setMotors(-TURN_SPEED, TURN_SPEED); else setMotors(TURN_SPEED, -TURN_SPEED);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    for (byte i = 0; i < 6; i++) {
      int v = analogRead(IR_PINS[i]);
      if (v < lo[i]) lo[i] = v;
      if (v > hi[i]) hi[i] = v;
    }
  }
  stopMotors();
}

void calibrate() {
  int lo[6], hi[6];
  for (byte i = 0; i < 6; i++) { lo[i] = 1023; hi[i] = 0; }
  Serial.println("Calibrating: robot will wiggle over the line...");
  sweepSample(-1, TURN_90_MS * 45UL / 100UL, lo, hi); delay(100);
  sweepSample(+1, TURN_90_MS * 90UL / 100UL, lo, hi); delay(100);
  sweepSample(-1, TURN_90_MS * 90UL / 100UL, lo, hi); delay(100);
  sweepSample(+1, TURN_90_MS * 45UL / 100UL, lo, hi); delay(100);
  for (byte i = 0; i < 6; i++) {
    if (hi[i] - lo[i] >= 150) {
      if (BLACK_IS_HIGH) { whiteRef[i] = lo[i]; blackRef[i] = hi[i]; }
      else               { whiteRef[i] = hi[i]; blackRef[i] = lo[i]; }
    } else {
      Serial.print("WARNING: sensor "); Serial.print(i); Serial.println(" saw little contrast, default used");
    }
    Serial.print("S"); Serial.print(i); Serial.print(" white="); Serial.print((int)whiteRef[i]);
    Serial.print(" black="); Serial.println((int)blackRef[i]);
  }
}

void runTurnTest() {
  Serial.println("TEST 90 left");   timedPivot(-1, TURN_90_MS);        delay(1500);
  Serial.println("TEST 90 right");  timedPivot(+1, TURN_90_MS);        delay(1500);
  Serial.println("TEST 180");       timedPivot(-1, TURN_90_MS * 2UL);  delay(1500);
  Serial.println("TEST 360 left");  timedPivot(-1, TURN_90_MS * 4UL);  delay(1500);
  Serial.println("TEST 360 right"); timedPivot(+1, TURN_90_MS * 4UL);  delay(500);
  Serial.println("Done. 360 must end at the start heading; if not, change TURN_90_MS.");
}

void waitForButton() {
  stopMotors();
  Serial.println("Press START");
  while (digitalRead(BUTTON_PIN) == HIGH) {
    if (millis() - lastDebugMs > 250) {
      lastDebugMs = millis();
      for (byte i = 0; i < 6; i++) { Serial.print(analogRead(IR_PINS[i])); Serial.print('\t'); }
      Serial.println();
    }
    delay(5);
  }
  delay(40);
  while (digitalRead(BUTTON_PIN) == LOW) delay(10);
}

void startRun() {
  if (USE_AUTO_CAL && !calibrated) { calibrate(); calibrated = true; }
  delay(START_DELAY_MS);
  replayMode = (LEVEL != 1) && mapped;
  if (!replayMode) sp = 0;
  replayIdx = 0;
  resetPid();
  lineSeen = false; allBlackSince = 0; jConfirm = 0;
  runStart = millis();
  ignoreUntil = millis() + COOLDOWN_MS;
  running = true;
  Serial.print("RUN START - LEVEL "); Serial.print(LEVEL);
  Serial.println(replayMode ? " - REPLAY of optimised path" : " - EXPLORE (left-hand + stack)");
}

// ====================== MAIN ======================
void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT); pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT); pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);
  stopMotors();
  setDefaultRefs();
  Serial.begin(115200);
  delay(300);
  Serial.println("Line + Maze Solver v10");
}

void loop() {
  if (!running) {
    waitForButton();
    if (TURN_TEST_MODE) { delay(START_DELAY_MS); runTurnTest(); return; }
    startRun();
    return;
  }

  if (millis() - runStart > RUN_TIMEOUT_MS) { failSafe("time limit"); return; }

  byte count = readSensors();

  // first, find the line (robot may start just before it)
  if (!lineSeen) {
    if (count > 0) { lineSeen = true; resetPid(); }
    else {
      setMotors(INCH_SPEED, INCH_SPEED);
      if (millis() - runStart > NOLINE_TIMEOUT_MS) failSafe("no line found at start");
      return;
    }
  }

  // LEVEL 1: Stop Node = all sensors black for a moment
  if (LEVEL == 1) {
    if (count >= 5) {
      if (allBlackSince == 0) allBlackSince = millis();
      else if (millis() - allBlackSince >= FINISH_CONFIRM_MS) { finishRun(); return; }
    } else allBlackSince = 0;
  }

  // LEVEL 2/3: junction = wide black touching an outer sensor, seen twice in a row
  if (LEVEL != 1) {
    bool cand = (millis() >= ignoreUntil) && count >= JUNCTION_MIN_BLACK && (sensorBlack[0] || sensorBlack[5]);
    if (cand) {
      if (++jConfirm >= JUNCTION_CONFIRM_READS) { jConfirm = 0; handleJunction(); return; }
    } else jConfirm = 0;
  }

  // line lost
  if (count == 0 || (blackness[0] + blackness[1] + blackness[2] + blackness[3] + blackness[4] + blackness[5]) < LOST_EPS) {
    if (lostSince == 0) lostSince = millis();
    unsigned long lost = millis() - lostSince;
    float ae = lastError < 0 ? -lastError : lastError;
    if (ae >= RECOVER_ERR && lost < RECOVER_MAX_MS) {
      // line left the sensors on a curve: pivot back toward it
      if (lastError < 0) setMotors(-40, LOST_PIVOT_SPEED); else setMotors(LOST_PIVOT_SPEED, -40);
    } else if (LEVEL != 1 && millis() >= ignoreUntil && lost >= DEAD_END_MS) {
      handleDeadEnd();
    } else if (lost < DROPOUT_MS) {
      setMotors(lastLeftCmd, lastRightCmd);        // tiny dropout (glare flicker): keep going
    } else if (LEVEL == 1 && lost > SEARCH_MAX_MS) {
      failSafe("line lost");
    } else {
      // STOP driving forward and SEARCH for the line again
      static int searchDir = 1;
      static unsigned long lastSwap = 0;
      if (lastError < -0.5)      setMotors(-TURN_SPEED, TURN_SPEED);   // line was on the left
      else if (lastError > 0.5)  setMotors(TURN_SPEED, -TURN_SPEED);   // line was on the right
      else {                                                           // unknown: sweep
        if (millis() - lastSwap > SEARCH_SWAP_MS) { searchDir = -searchDir; lastSwap = millis(); }
        if (searchDir < 0) setMotors(-TURN_SPEED, TURN_SPEED); else setMotors(TURN_SPEED, -TURN_SPEED);
      }
    }
    return;
  }
  lostSince = 0;

  followLinePID();
}
