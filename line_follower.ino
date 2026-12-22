// ===================== Pin Configuration =====================
const int sensorPins[] = {A0, A1, A2, A3, A4, A5, A6, A7};
const int buttonPin = 12;

// Left Motor
const int pwmA = 5;
const int ain1 = 7;
const int ain2 = 8;

// Right Motor
const int pwmB = 6;
const int bin1 = 9;
const int bin2 = 10;

// ===================== Hardware direction flags =====================
// If the robot steers AWAY from the line (spins toward the wrong side), try these:
const bool SENSORS_REVERSED = false;   // true if A0 is physically on the RIGHT side
const bool MOTORS_SWAPPED   = false;   // true if "left" motor is physically the right one

// ===================== Line colour (automatic) =====================
// AUTO_LINE_COLOR = true : robot detects by itself, while running, whether the line is
//                          BLACK on a white surface or WHITE on a black surface, and
//                          switches automatically. ONE calibration is enough for both.
// AUTO_LINE_COLOR = false: no switching; WHITE_LINE below is used all the time.
const bool AUTO_LINE_COLOR = true;
const bool WHITE_LINE = false;          // false = black line on white, true = white line on black
const int  POLARITY_CONFIRM = 2;        // loops (x5ms) the new colour must be seen before switching.
                                        // Keep this SMALL (2-5): in the wrong colour mode the robot steers
                                        // away from the line, so a long confirm time never gets completed.

// ---- Transition safety net ----
// In the WRONG colour mode the robot sees the whole surface as "line" (almost every sensor ON).
// When that happens the robot keeps steering from the LAST KNOWN line position (it is NOT forced
// straight) and ignores corner detection, and if it lasts STUCK_CONFIRM loops it flips the colour
// mode by itself and restarts the PD memory.
const int  ALL_ON_COUNT  = 6;           // this many sensors ON at once = pattern is not trustworthy
const int  STUCK_CONFIRM = 10;          // loops (x5ms) of that pattern before forcing a mode flip
int  stuckCount = 0;

bool whiteLine = WHITE_LINE;            // current line colour mode (changes automatically)
long raw[8];                            // calibrated values BEFORE colour flip (1000 = dark)
int  polarityCount = 0;

// ===================== Calibration =====================
int sensorMin[8];
int sensorMax[8];
long cal[8];                        // values 0-1000, high = line (index 0 = left, 7 = right)
unsigned int lastPosition = 3500;
bool lineLost = false;

// ---- Auto-calibration settings (robot spins by itself) ----
const int  CAL_SPEED    = 100;      // spin speed during calibration (0-255). Raise if it doesn't move.
const unsigned long CAL_SWEEP_MS = 430;   // length of one "quarter" sweep. Increase for a wider sweep.
const unsigned long CAL_START_DELAY_MS = 1000; // time to take your hand away before it starts moving
const int  CAL_MIN_RANGE = 100;     // a sensor with (max - min) below this is flagged as a bad calibration

// ===================== PD Settings =====================
const int setpoint = 3500;
float Kp = 0.03;
float Kd = 0.2;                    // if the robot jitters, lower this (e.g. 0.10); if it wobbles, raise it
long  lastError = 0;
float dFiltered = 0;                // smoothed derivative

const int baseRPM = 190;
const int maxRPM  = 255;            // analogWrite max is 255 (values above wrap around)

const unsigned long LOOP_MS = 5;
unsigned long lastLoopTime = 0;
unsigned long lastPrintTime = 0;

// ===================== Sharp Turn Settings =====================
const int  LINE_T = 500;                          // calibrated value above this = on the line
const int  MIN_SENSORS_TURN = 5;                  // a real 90-degree bar covers many sensors (4 was too easy to trigger on tight curves)
const int  TURN_CONFIRM = 3;                      // loops (x5ms) the corner pattern must last before it counts as a corner
const int  TURN_SPEED = 150;                      // rotation speed for real 90-degree corners
const int  LOST_TURN_SPEED = 95;                 // rotation speed when the line is lost (slower)
const unsigned long FORWARD_BEFORE_TURN_MS = 40;
const unsigned long TURN_TIMEOUT_MS = 2000;       // raised a bit because the lost-line rotation is slower
const unsigned long TURN_COOLDOWN_MS = 200;       // ignore turn detection right after a turn
const int  LOST_CONFIRM = 6;                      // loops (x5ms) line must be gone before pivoting

unsigned long lastTurnEnd = 0;
int lostCount = 0;
int turnLeftCount = 0;
int turnRightCount = 0;

// ===================== After the white-line section =====================
// When the robot leaves the white line (black surface) and the colour mode switches back to
// BLACK line on WHITE surface, the black line may start with a turn. If the line is lost within
// POST_WHITE_WINDOW_MS after that switch, the robot pivots in POST_WHITE_TURN_DIR instead of
// driving straight.
const bool POST_WHITE_TURN_ENABLE = true;
const int  POST_WHITE_TURN_DIR    = +1;      // +1 = turn RIGHT, -1 = turn LEFT
const unsigned long POST_WHITE_WINDOW_MS = 1500;   // how long after the switch this rule is active
const unsigned long POST_WHITE_FORWARD_MS = 0;     // drive straight this long before pivoting (raise if the turn is further ahead)
unsigned long postWhiteUntil = 0;

// Corner detection stays active up to this many sensors ON (a corner bar can cover 6-7 sensors)
const int CORNER_MAX_ON = 7;

// ===================== Curve handling =====================
// On a tight curve the line is under the sensors at a slant, the error grows quickly and the
// robot overshoots. Slowing down in proportion to the error gives it time to follow the curve.
const float CURVE_SLOW_GAIN = 0.035;    // speed removed per unit of |error|  (0 = no slowdown)
const float SLOW_D_GAIN     = 0.20;     // extra speed removed when the error is changing fast (entering a curve)
const int   CURVE_MIN_RPM   = 110;      // never slower than this while following a curve
const float KP_CURVE_BOOST  = 1.0;      // Kp grows with |error|: Kp x (1 + boost x |error|/3500). 0 = fixed Kp
const int   LOST_SIDE_LOW   = 2000;     // line lost with last position below this  -> pivot LEFT
const int   LOST_SIDE_HIGH  = 5000;     // line lost with last position above this  -> pivot RIGHT
// Sign of the D term:  -1 = same as your current code (lastError - error)
//                      +1 = standard PD (error - lastError). If the robot misses curves, try +1.
const int   D_DIR           = -1;

enum SystemState {
  WAIT_FOR_START,
  CALIBRATING,
  WAIT_FOR_RUN,
  LIVE_VISUALIZATION
};
SystemState currentState = WAIT_FOR_START;

// ===================== Setup =====================
void setup() {
  Serial.begin(115200);
  pinMode(buttonPin, INPUT);

  pinMode(pwmA, OUTPUT); pinMode(ain1, OUTPUT); pinMode(ain2, OUTPUT);
  pinMode(pwmB, OUTPUT); pinMode(bin1, OUTPUT); pinMode(bin2, OUTPUT);
  stopMotors();

  for (int i = 0; i < 8; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  Serial.println("=========================================");
  Serial.println("System Ready.");
  Serial.println("Place the robot with the sensors over the line.");
  Serial.println("Press Button (D12) to START AUTO-CALIBRATION.");
  Serial.println("=========================================");
}

// ===================== Main Loop =====================
void loop() {
  bool buttonPressed = (digitalRead(buttonPin) == HIGH);

  switch (currentState) {

    case WAIT_FOR_START:
      if (buttonPressed) {
        delay(300);
        Serial.println("\n[1/2] --- AUTO CALIBRATION ---");
        Serial.println("Robot will spin left and right by itself. Keep hands clear...");
        currentState = CALIBRATING;
      }
      break;

    case CALIBRATING:
      autoCalibrate();
      currentState = WAIT_FOR_RUN;
      Serial.println("\n[2/2] Place the robot on the line, then press Button (D12) to RUN.");
      break;

    case WAIT_FOR_RUN:
      if (buttonPressed) {
        delay(300);

        // Decide the starting line colour right away from what the sensors see now
        whiteLine = WHITE_LINE;
        polarityCount = 0;
        readLinePosition();
        updatePolarity(true);
        Serial.println(whiteLine ? "Line colour: WHITE line on BLACK surface"
                                 : "Line colour: BLACK line on WHITE surface");

        Serial.println("\n--- LIVE TRACKING & MOTOR ENGAGED (press button to stop) ---");
        Serial.println("POSITION\tERROR\tP\tD\tLEFT\tRIGHT\tMODE");
        Serial.println("-----------------------------------------------------------------");
        lastError = 0;
        dFiltered = 0;
        lostCount = 0;
        turnLeftCount = 0;
        turnRightCount = 0;
        postWhiteUntil = 0;
        lastPosition = 3500;
        lastTurnEnd = millis();
        lastLoopTime = millis();
        currentState = LIVE_VISUALIZATION;
      }
      break;

    case LIVE_VISUALIZATION: {
      if (buttonPressed) {
        delay(300);
        stopMotors();
        Serial.println("-> Motors stopped. Press button to run again.");
        currentState = WAIT_FOR_RUN;
        break;
      }

      if (millis() - lastLoopTime < LOOP_MS) break;
      lastLoopTime = millis();

      unsigned int currentPosition = readLinePosition();

      // Check if the line colour changed (black-on-white <-> white-on-black)
      bool flipped = updatePolarity(false);

      // Count how many sensors see the line
      int onCount = countOn();

      // Safety net: almost every sensor "on the line" for a while = wrong colour mode -> flip it
      if (AUTO_LINE_COLOR) {
        if (onCount >= ALL_ON_COUNT) stuckCount++; else stuckCount = 0;
        if (stuckCount >= STUCK_CONFIRM) {
          whiteLine = !whiteLine;
          stuckCount = 0;
          polarityCount = 0;
          flipped = true;
        }
      }

      if (flipped) {
        currentPosition = readLinePosition();   // re-read with the new colour mode
        onCount = countOn();
        stuckCount = 0;
        lostCount = 0;
        if (!whiteLine) postWhiteUntil = millis() + POST_WHITE_WINDOW_MS;   // switched back to BLACK line
        Serial.println(whiteLine ? ">> Line colour changed: WHITE line on BLACK surface"
                                 : ">> Line colour changed: BLACK line on WHITE surface");
      }

      // ---------- Sharp 90-degree turn detection ----------
      if (onCount <= CORNER_MAX_ON && millis() - lastTurnEnd > TURN_COOLDOWN_MS) {

        // Wide bar touching only one edge must last TURN_CONFIRM loops, so a slanted curve crossing
        // the sensors for a moment is not mistaken for a 90-degree corner
        bool leftBar  = (onCount >= MIN_SENSORS_TURN && cal[0] > LINE_T && cal[7] < LINE_T);
        bool rightBar = (onCount >= MIN_SENSORS_TURN && cal[7] > LINE_T && cal[0] < LINE_T);
        turnLeftCount  = leftBar  ? turnLeftCount  + 1 : 0;
        turnRightCount = rightBar ? turnRightCount + 1 : 0;

        if (turnLeftCount >= TURN_CONFIRM)  { turnLeftCount = 0; turnRightCount = 0; doSharpTurn(-1, TURN_SPEED, FORWARD_BEFORE_TURN_MS); break; }
        if (turnRightCount >= TURN_CONFIRM) { turnLeftCount = 0; turnRightCount = 0; doSharpTurn(+1, TURN_SPEED, FORWARD_BEFORE_TURN_MS); break; }

        // Line completely lost: confirm for several loops, then pivot toward last side seen (slower)
        if (lineLost) lostCount++; else lostCount = 0;

        if (lostCount >= LOST_CONFIRM) {
          // Line lost right after the white-line section: turn the configured way instead of going straight
          if (POST_WHITE_TURN_ENABLE && millis() < postWhiteUntil) {
            postWhiteUntil = 0;
            doSharpTurn(POST_WHITE_TURN_DIR, LOST_TURN_SPEED, POST_WHITE_FORWARD_MS);
            break;
          }
          // pivot immediately (no forward step) so the robot does not run further off the curve
          if (lastPosition < LOST_SIDE_LOW)       { doSharpTurn(-1, LOST_TURN_SPEED, 0); break; }
          else if (lastPosition > LOST_SIDE_HIGH) { doSharpTurn(+1, LOST_TURN_SPEED, 0); break; }
          // otherwise: gap in the line, just keep going with PD on last position
        }
      } else {
        turnLeftCount = 0;
        turnRightCount = 0;
      }

      // ---------- PD control ----------
      long error = setpoint - (long)currentPosition;
      if (flipped) { lastError = error; dFiltered = 0; }   // avoid a D kick when the colour mode switches
      long rawD = D_DIR * (error - lastError);
      lastError = error;

      dFiltered = 0.6 * dFiltered + 0.4 * rawD;   // low-pass the derivative

      // Kp grows with |error| so tight curves get a stronger correction than straights
      float kpNow = Kp * (1.0 + KP_CURVE_BOOST * (abs(error) / 3500.0));
      float pTerm = kpNow * error;
      float dTerm = Kd * dFiltered;
      long correction = (long)(pTerm + dTerm);

      // Slow down as the error grows or changes fast (tight curves), never below CURVE_MIN_RPM
      int speedNow = baseRPM - (int)(CURVE_SLOW_GAIN * abs(error) + SLOW_D_GAIN * fabs(dFiltered));
      speedNow = constrain(speedNow, CURVE_MIN_RPM, baseRPM);

      long leftMotorVal  = speedNow - correction;
      long rightMotorVal = speedNow + correction;

      // Normal following: no reverse (reverse during normal PD causes wild oscillation)
      leftMotorVal  = constrain(leftMotorVal,  0, maxRPM);
      rightMotorVal = constrain(rightMotorVal, 0, maxRPM);

      setMotors(leftMotorVal, rightMotorVal);

      if (millis() - lastPrintTime >= 100) {
        lastPrintTime = millis();
        Serial.print(currentPosition); Serial.print("\t\t");
        Serial.print(error);           Serial.print("\t");
        Serial.print(pTerm);           Serial.print("\t");
        Serial.print(dTerm);           Serial.print("\t");
        Serial.print(leftMotorVal);    Serial.print("\t");
        Serial.print(rightMotorVal);   Serial.print("\t");
        Serial.println(whiteLine ? "W" : "B");
      }
      break;
    }
  }
}

// ===================== Auto Line Colour Detection =====================
// Number of sensors that currently see "the line" (after the colour flip)
int countOn() {
  int c = 0;
  for (int i = 0; i < 8; i++) if (cal[i] > LINE_T) c++;
  return c;
}

// Works out the SURFACE colour from the two outermost sensors (0 and 7).
// When the line is somewhere in the middle, both edge sensors are looking at the surface,
// so they always agree. When they disagree, one of them is on a corner bar / the line is at the
// edge, so we do not decide (the current mode is kept).
// Uses the un-flipped values (raw[], 1000 = dark):
//  - both edges DARK  and at least one inner sensor LIGHT -> dark surface, WHITE line -> return +1
//  - both edges LIGHT and at least one inner sensor DARK  -> light surface, BLACK line -> return -1
//  - edges disagree, or all 8 sensors identical (wide bar / no line yet)  -> undecided  -> return 0
// This works for ANY line width and for a change in either direction, at any point on the track.
int detectPolarity() {
  int darkCount = 0;
  for (int i = 0; i < 8; i++) if (raw[i] > LINE_T) darkCount++;

  bool leftDark  = (raw[0] > LINE_T);
  bool rightDark = (raw[7] > LINE_T);

  if (leftDark != rightDark) return 0;                 // edges disagree: do not decide

  if (leftDark)  return (darkCount < 8)  ? +1 : 0;     // dark surface, some inner sensor sees the line
  else           return (darkCount >= 1) ? -1 : 0;     // light surface, some inner sensor sees the line
}

// Switches whiteLine after the new colour is seen POLARITY_CONFIRM times (undecided loops only
// count down slowly, they do not reset the counter). immediate = true switches at once
// (used when the run starts). Returns true if it switched.
bool updatePolarity(bool immediate) {
  if (!AUTO_LINE_COLOR) return false;

  int d = detectPolarity();
  if (d == 0) { if (polarityCount > 0) polarityCount--; return false; }

  bool want = (d > 0);
  if (want == whiteLine) { polarityCount = 0; return false; }

  polarityCount++;
  if (immediate || polarityCount >= POLARITY_CONFIRM) {
    whiteLine = want;
    polarityCount = 0;
    return true;
  }
  return false;
}

// ===================== Auto Calibration =====================
// Spins the robot in place: LEFT (1x), RIGHT (2x), LEFT (1x) -> ends roughly where it started,
// while recording min/max of every sensor.
void autoCalibrate() {
  // Reset min/max
  for (int i = 0; i < 8; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  Serial.println("Starting in 1 second...");
  delay(CAL_START_DELAY_MS);

  calSweep(-1, CAL_SWEEP_MS);        // sweep left
  calSweep(+1, CAL_SWEEP_MS * 2);    // sweep right (passes center, goes to far right)
  calSweep(-1, CAL_SWEEP_MS);        // come back to center

  stopMotors();
  delay(200);

  // Check calibration quality
  bool ok = true;
  Serial.println("Sensor ranges (min-max):");
  for (int i = 0; i < 8; i++) {
    Serial.print("  S"); Serial.print(i);
    Serial.print(": "); Serial.print(sensorMin[i]);
    Serial.print(" - "); Serial.println(sensorMax[i]);
    if (sensorMax[i] - sensorMin[i] < CAL_MIN_RANGE) {
      ok = false;
      Serial.print("  !! Sensor "); Serial.print(i);
      Serial.println(" saw too little change (check wiring / height / sweep width)");
    }
  }

  if (ok) Serial.println("-> Auto calibration DONE.");
  else    Serial.println("-> Calibration finished with warnings. Try a larger CAL_SWEEP_MS or CAL_SPEED, or re-run.");
}

// dir = -1 : spin LEFT, dir = +1 : spin RIGHT. Samples sensors the whole time.
void calSweep(int dir, unsigned long durationMs) {
  if (dir < 0) setMotors(-CAL_SPEED,  CAL_SPEED);
  else         setMotors( CAL_SPEED, -CAL_SPEED);

  unsigned long t0 = millis();
  while (millis() - t0 < durationMs) {
    for (int i = 0; i < 8; i++) {
      int rawValue = analogRead(sensorPins[i]);
      if (rawValue < sensorMin[i]) sensorMin[i] = rawValue;
      if (rawValue > sensorMax[i]) sensorMax[i] = rawValue;
    }
  }
  stopMotors();
  delay(50);   // short pause between sweeps to reduce wheel slip
}

// ===================== Sharp Turn =====================
// dir = -1 : pivot LEFT, dir = +1 : pivot RIGHT, spd = rotation speed (0-255), fwdMs = forward drive before pivoting
void doSharpTurn(int dir, int spd, unsigned long fwdMs) {
  Serial.println(dir < 0 ? ">> SHARP LEFT" : ">> SHARP RIGHT");

  if (fwdMs > 0) {
    setMotors(baseRPM, baseRPM);
    delay(fwdMs);
  }

  if (dir < 0) setMotors(-spd,  spd);
  else         setMotors( spd, -spd);

  unsigned long t0 = millis();
  bool found = false;
  while (millis() - t0 < TURN_TIMEOUT_MS) {
    readLinePosition();
    if (updatePolarity(false)) readLinePosition();   // surface may change during the pivot
    bool centerOn = (cal[3] > LINE_T) || (cal[4] > LINE_T);
    bool outerOff = (cal[0] < LINE_T) && (cal[7] < LINE_T);
    if (centerOn && outerOff && !lineLost) { found = true; break; }
  }

  if (!found) {
    stopMotors();
    Serial.println("!! Line not found - stopped.");
    currentState = WAIT_FOR_RUN;
    return;
  }

  // Reset controller memory so there is no big kick after the turn
  lastError = 0;
  dFiltered = 0;
  lostCount = 0;
  lastPosition = 3500;
  lastTurnEnd = millis();
}

// ===================== Sensor Reading =====================
unsigned int readLinePosition() {
  unsigned long numerator = 0;
  unsigned long denominator = 0;

  for (int i = 0; i < 8; i++) {
    int pin = SENSORS_REVERSED ? sensorPins[7 - i] : sensorPins[i];
    int mn  = SENSORS_REVERSED ? sensorMin[7 - i]  : sensorMin[i];
    int mx  = SENSORS_REVERSED ? sensorMax[7 - i]  : sensorMax[i];

    int rawValue = analogRead(pin);
    long v = 0;
    if (mx > mn) v = map(rawValue, mn, mx, 0, 1000);
    v = constrain(v, 0, 1000);
    raw[i] = v;                                  // keep the un-flipped value for colour detection
    if (whiteLine && mx > mn) v = 1000 - v;      // white line on black surface: flip so "line" = high value
    cal[i] = v;

    numerator   += (unsigned long)v * (i * 1000UL);
    denominator += v;
  }

  lineLost = (denominator < 150);

  if (lineLost) {
    if (lastPosition < 1000) return 0;
    if (lastPosition > 6000) return 7000;
    return lastPosition;
  }

  // Almost every sensor ON = wrong colour mode / wide patch: the pattern is not a real line,
  // so do NOT use it. Keep the last known line position (no jump to the centre).
  int onNow = 0;
  for (int i = 0; i < 8; i++) if (cal[i] > LINE_T) onNow++;
  if (onNow >= ALL_ON_COUNT) return lastPosition;

  lastPosition = numerator / denominator;
  return lastPosition;
}

// ===================== Motor Helpers =====================
// Signed speed: positive = forward, negative = reverse
void setMotors(int left, int right) {
  if (MOTORS_SWAPPED) { int t = left; left = right; right = t; }

  left  = constrain(left,  -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(ain1, left  >= 0 ? HIGH : LOW);
  digitalWrite(ain2, left  >= 0 ? LOW  : HIGH);
  digitalWrite(bin1, right >= 0 ? HIGH : LOW);
  digitalWrite(bin2, right >= 0 ? LOW  : HIGH);

  analogWrite(pwmA, abs(left));
  analogWrite(pwmB, abs(right));
}

void stopMotors() {
  analogWrite(pwmA, 0);
  analogWrite(pwmB, 0);
  digitalWrite(ain1, LOW);
  digitalWrite(ain2, LOW);
  digitalWrite(bin1, LOW);
  digitalWrite(bin2, LOW);
}
