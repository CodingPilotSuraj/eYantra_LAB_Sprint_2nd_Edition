// e-Yantra Task 2B : line following + obstacle avoiding (right-hand rule)

// ---------- Pins ----------
const int PWMA = 6, AIN1 = A1, AIN2 = A0;   // left motor
const int PWMB = 5, BIN1 = A2, BIN2 = A3;   // right motor
const int CS = 10, DOUT = 11, ADDR = 12, CLK = 13;  // TLC1543
const int TRIG = 3, ECHO = 2;               // HC-SR04

// ---------- Sensor ----------
const int RAW_BLACK = 130;
const int RAW_WHITE = 930;
const int WHITE_TH  = 650;   // 0..1000, above this = white line

// ---------- Speed and PID ----------
const int BASE_SPEED = 100;
const int TURN_SPEED = 100;
float kp = 0.08;
float kd = 0.60;

// ---------- Tuning ----------
const unsigned long ADVANCE_MS   = 300;  // drive from sensor bar to wheel axle
const unsigned long GAP_MS       = 600;
const unsigned long MIN_TURN_MS  = 150;
const unsigned long MIN_UTURN_MS = 500;
const float BOX_CM = 12.0;

enum State { FOLLOW, AT_RIGHT, AT_GAP, TURNING, DONE };
State state = FOLLOW;

int v[5];
long lastPosition = 2000;
long previousError = 0;
int turnDir = 1;                 // +1 right, -1 left
unsigned long stateStart = 0;
unsigned long turnMin = 0;
unsigned long leftSeenMs = 0;
unsigned long ignoreUntil = 0;
unsigned long boxStart = 0;
unsigned long lastPing = 0;
unsigned long lastPrint = 0;
bool turnCleared = false;
bool stayedAllWhite = true;
int rightTicks = 0;
int nearCount = 0;

// ---------- Motors ----------
void setMotor(int in1, int in2, int pwm, int speed) {
  digitalWrite(in1, speed < 0 ? HIGH : LOW);
  digitalWrite(in2, speed > 0 ? HIGH : LOW);
  analogWrite(pwm, constrain(abs(speed), 0, 255));
}

void setMotors(int left, int right) {
  setMotor(AIN1, AIN2, PWMA, left);
  setMotor(BIN1, BIN2, PWMB, right);
}

// ---------- Line sensors ----------
int adcTransfer(byte ch) {
  int value = 0;
  digitalWrite(CS, LOW);
  delayMicroseconds(2);
  for (int i = 0; i < 10; i++) {
    digitalWrite(ADDR, (i < 4) ? ((ch >> (3 - i)) & 1) : LOW);
    value = (value << 1) | digitalRead(DOUT);
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }
  digitalWrite(CS, HIGH);
  delayMicroseconds(25);
  return value;
}

void readSensors() {
  adcTransfer(0);
  for (int i = 0; i < 5; i++) {
    int raw = adcTransfer(i + 1);
    long x = (long)(raw - RAW_BLACK) * 1000L / (RAW_WHITE - RAW_BLACK);
    v[i] = constrain(x, 0, 1000);
  }
}

// ---------- Ultrasonic ----------
bool boxAhead() {
  if (millis() - lastPing < 40) return false;
  lastPing = millis();
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long t = pulseIn(ECHO, HIGH, 6000);
  float cm = (t == 0) ? 999 : t * 0.0343 / 2;
  nearCount = (cm < BOX_CM) ? nearCount + 1 : 0;
  return nearCount >= 2;
}

// Position of the white patch closest to where the line was last seen
// (so side branches do not pull the robot off). Returns -1 if no line.
long linePosition() {
  long best = -1;
  int i = 0;
  while (i < 5) {
    if (v[i] < 300) { i++; continue; }
    long sum = 0, total = 0;
    int peak = 0;
    while (i < 5 && v[i] >= 300) {
      sum += (long)v[i] * i * 1000L;
      total += v[i];
      peak = max(peak, v[i]);
      i++;
    }
    long p = sum / total;
    if (peak >= WHITE_TH && (best < 0 || abs(p - lastPosition) < abs(best - lastPosition)))
      best = p;
  }
  return best;
}

void changeState(State s) {
  state = s;
  stateStart = millis();
}

void startTurn(int dir, unsigned long minMs) {
  turnDir = dir;
  turnMin = minMs;
  turnCleared = false;
  changeState(TURNING);
}

void followAgain() {
  lastPosition = 2000;
  previousError = 0;
  rightTicks = 0;
  leftSeenMs = 0;
  ignoreUntil = millis() + 300;
  changeState(FOLLOW);
}

void setup() {
  Serial.begin(115200);
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(CS, OUTPUT);
  pinMode(DOUT, INPUT);
  pinMode(ADDR, OUTPUT);
  pinMode(CLK, OUTPUT);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  digitalWrite(CS, HIGH);
  digitalWrite(CLK, LOW);
  setMotors(0, 0);
}

void loop() {
  readSensors();
  unsigned long now = millis();

  bool w0 = v[0] > WHITE_TH, w2 = v[2] > WHITE_TH, w4 = v[4] > WHITE_TH;
  bool allWhite = w0 && v[1] > WHITE_TH && w2 && v[3] > WHITE_TH && w4;

  if (state != TURNING && state != DONE && boxAhead()) {
    nearCount = 0;
    startTurn(1, MIN_UTURN_MS);          // turn round
  }

  switch (state) {
    case FOLLOW: {
      // START box / END box: all white for a long time
      if (allWhite) {
        if (boxStart == 0) boxStart = now;
      } else {
        boxStart = 0;
      }
      if (boxStart != 0 && now - boxStart > 500) {
        ignoreUntil = now + 600;
        lastPosition = 2000;
        previousError = 0;
        setMotors(BASE_SPEED, BASE_SPEED);
        if (now > 6000 && now - boxStart > 1200) changeState(DONE);
        break;
      }

      if (w0 && w2) leftSeenMs = now;

      // right-hand rule: a road to the right is taken first
      rightTicks = (w4 && w2 && now >= ignoreUntil) ? rightTicks + 1 : 0;
      if (rightTicks >= 2) {
        rightTicks = 0;
        stayedAllWhite = true;
        changeState(AT_RIGHT);
        break;
      }

      long p = linePosition();
      if (p < 0) {                         // line ended
        if (previousError <= -1500)     startTurn(-1, MIN_TURN_MS);
        else if (previousError >= 1500) startTurn(1, MIN_TURN_MS);
        else changeState(AT_GAP);
        break;
      }

      lastPosition = p;
      long error = p - 2000;
      int correction = kp * error + kd * (error - previousError);
      previousError = error;
      int base = BASE_SPEED - abs(error) / 50;
      setMotors(constrain(base + correction, -100, 200),
                constrain(base - correction, -100, 200));
      break;
    }

    case AT_RIGHT: {                       // bring the wheels to the junction
      if (!allWhite) stayedAllWhite = false;
      setMotors(BASE_SPEED, BASE_SPEED);
      if (now - stateStart >= ADVANCE_MS) {
        if (stayedAllWhite) {              // it is a box, not a junction
          ignoreUntil = now + 600;
          changeState(FOLLOW);
        } else {
          startTurn(1, MIN_TURN_MS);
        }
      }
      break;
    }

    case AT_GAP: {                         // no line: check a little further
      setMotors(BASE_SPEED, BASE_SPEED);
      if (w2) {
        lastPosition = 2000;
        changeState(FOLLOW);
      } else if (now - stateStart >= GAP_MS) {
        if (leftSeenMs != 0 && now - leftSeenMs < 1200) startTurn(-1, MIN_TURN_MS);
        else startTurn(1, MIN_UTURN_MS);   // dead end
      }
      break;
    }

    case TURNING: {
      setMotors(turnDir * TURN_SPEED, -turnDir * TURN_SPEED);
      if (v[2] < 300) turnCleared = true;
      if (turnCleared && w2 && now - stateStart >= turnMin) followAgain();
      else if (now - stateStart > 4000) followAgain();
      break;
    }

    case DONE:
      setMotors(0, 0);
      break;
  }

  if (now - lastPrint >= 200) {
    lastPrint = now;
    Serial.println(state);
  }

  delay(3);
}
