#include <stdint.h>

const int PWMA = 6;
const int AIN1 = A1;
const int AIN2 = A0;

const int PWMB = 5;
const int BIN1 = A2;
const int BIN2 = A3;

const uint8_t CS = 10;
const uint8_t DOUT = 11;
const uint8_t ADDR = 12;
const uint8_t CLK = 13;

const int RAW_BLACK = 200;             //was 180
const int RAW_WHITE = 950;
const long CENTROID_FLOOR = 0;         //was 220
const long BIN_THRESH = 550;           //was 520
const long LINE_THRESH = 350;
 
const int BASE_SPEED = 165;            //was 115
const int MIN_CRUISE = 90;             //was 75
const int MIN_SPEED = -150;
const int MAX_SPEED = 240;
 
const int TURN_OUTER = 135;
const int TURN_INNER = 80;
const int RECOVER_SPEED = 135;         //was 115
 
const unsigned long LOOP_MS = 5; 
const unsigned long MIN_TURN_MS = 140;
const unsigned long MAX_TURN_MS = 1200;
const unsigned long STARTUP_IGNORE_MS = 3000;
const unsigned long END_HOLD_MS = 500;             //was 220
const unsigned long TURN_COOLDOWN_MS = 180; 
const unsigned long TURN_END_ABORT_MS = 100;
const int CORNER_CONFIRM_TICKS = 3;
// const unsigned long PROBE_MS = 85; 
float kp = 0.095;                   //was 0.080
float ki = 0.0;
float kd = 1.20;                    //was 0.65

enum RobotState {
  STATE_FOLLOW,
  STATE_TURN_RIGHT,
  STATE_TURN_LEFT,
  STATE_RECOVER,
  STATE_STOP
  // STATE_PROBE
};

RobotState state = STATE_FOLLOW;

long lastPosition = 2000;
long previousError = 0;
long integral = 0;
int lastTurnDir = 1;
bool lastWasEdge = false;   //global added
unsigned long lostStartMs = 0;         //global added

unsigned long turnStartMs = 0;
bool turnCleared = false;
unsigned long allWhiteStartMs = 0;
unsigned long lastTurnEndMs = 0;
int rightCornerTicks = 0;
int leftCornerTicks = 0;
// unsigned long probeStartMs = 0;
// bool probeSawRight = false;
// bool probeSawLeft = false;

unsigned long lastLoopMs = 0;
unsigned long lastPrintMs = 0;

void setMotors(int leftSpeed, int rightSpeed) {
  if (leftSpeed > 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  } else if (leftSpeed < 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    leftSpeed = -leftSpeed;
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
  }

   if (rightSpeed > 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  } else if (rightSpeed < 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    rightSpeed = -rightSpeed;
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
  }

  analogWrite(PWMA, constrain(leftSpeed, 0, 255));
  analogWrite(PWMB, constrain(rightSpeed, 0, 255));  
}

uint16_t adcTransfer(uint8_t ch) {
  uint16_t val=0;
  digitalWrite(CS, LOW);
  for(uint8_t i=0; i< 10; i++) {
    digitalWrite(ADDR, (i<4) ? ((ch>> (3-i)) & 1) : LOW);
    val = (val << 1) | digitalRead(DOUT);
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }
  for (uint8_t i=0; i< 2; i++) {
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }
  digitalWrite(CS, HIGH);
  delayMicroseconds(25);
  return val;
}

void readSensors(uint16_t s[5]) {
  adcTransfer(0);
  s[0] = adcTransfer(1);
  s[1] = adcTransfer(2);
  s[2] = adcTransfer(3);
  s[3] = adcTransfer(4);
  s[4] = adcTransfer(0);
}

void startTurn(RobotState turnState, unsigned long now) {
  state = turnState;
  turnStartMs = now;
  turnCleared = false;
  integral = 0;
  previousError = 0;
  rightCornerTicks = 0;
  leftCornerTicks = 0;
  lastTurnDir = (turnState == STATE_TURN_RIGHT) ? 1 : -1;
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
  digitalWrite(CS, HIGH);
  digitalWrite(CLK, LOW);
  digitalWrite(ADDR, LOW);

  setMotors(0, 0);
  lastLoopMs = millis();
  lastPrintMs = lastLoopMs; 
}

void loop() {
  unsigned long now = millis();
  if (now - lastLoopMs < LOOP_MS) {
    return;
  }
  lastLoopMs = now;

  uint16_t raw[5];
  readSensors(raw);

  long norm[5];
  bool b[5];
  long weightedSum = 0;
  long total = 0;
  uint16_t minRaw = 1023;
  uint16_t maxRaw = 0;

  for (int i=0; i<5; i++) {
    if (raw[i] < minRaw) minRaw = raw[i];
    if (raw[i] > maxRaw) maxRaw = raw[i];

    long v = ((long)raw[i] - RAW_BLACK) * 1000L / (RAW_WHITE - RAW_BLACK);
    v = constrain(v, 0L, 1000L);
    norm[i] = v;
    b[i] = (v >= BIN_THRESH);

    if (v >= CENTROID_FLOOR) {
      weightedSum += v * (i * 1000L);
      total +=v;
    }
  }

  bool onGreyFloor = (minRaw > 280) && (maxRaw < 750) && ((maxRaw - minRaw) < 140);
  bool linePresent = (!onGreyFloor) && (total >= LINE_THRESH);

  bool rightCorner = !onGreyFloor && b[2] && b[3] && b[4] && !b[0];
  bool leftCorner  = !onGreyFloor && b[0] && b[1] && b[2] && !b[4];
  bool allWhite = !onGreyFloor && b[0] && b[1] && b[2] && b[3] && b[4];
  if (allWhite) {
    if (allWhiteStartMs == 0) allWhiteStartMs = now;
  } else {
    allWhiteStartMs = 0;
  }

  long error = 0;
  int leftSpeed = 0;
  int rightSpeed = 0;

  switch (state) {
    case STATE_FOLLOW: {
      if (allWhite) {
        rightCornerTicks = 0;
        leftCornerTicks = 0;
        // if (now > STARTUP_IGNORE_MS && (now - allWhiteStartMs) >= END_HOLD_MS) {       
        //   state = STATE_STOP;
        //   leftSpeed = 0;
        //   rightSpeed = 0;
        // } else {                      //commented out this portion
        leftSpeed = BASE_SPEED;
        rightSpeed = BASE_SPEED;
        break;
      }

      if (now > 500 && now - lastTurnEndMs >= TURN_COOLDOWN_MS) {   //added now > 500
        if (rightCorner) {
          rightCornerTicks++;
          leftCornerTicks = 0;
        } else if (leftCorner) {
          rightCornerTicks = 0;
          leftCornerTicks++;
        } else {
          rightCornerTicks = 0;
          leftCornerTicks = 0;
        }
      } else {
          rightCornerTicks = 0;
          leftCornerTicks = 0;
      }
      
      if (rightCornerTicks >= CORNER_CONFIRM_TICKS) {
        startTurn(STATE_TURN_RIGHT, now);
        // state = STATE_PROBE;
        // probeStartMs = now;
        // probeSawRight = true;
        // probeSawLeft = false;
        // rightCornerTicks = 0;
        // leftCornerTicks = 0;
        // leftSpeed  = BASE_SPEED;
        // rightSpeed = BASE_SPEED;
        leftSpeed  = TURN_OUTER;
        rightSpeed = -TURN_INNER;
        
      } else if (leftCornerTicks >= CORNER_CONFIRM_TICKS) {
        startTurn(STATE_TURN_LEFT, now);
        // state = STATE_PROBE;
        // probeStartMs = now;
        // probeSawRight = false;
        // probeSawLeft = true;
        // rightCornerTicks = 0;
        // leftCornerTicks = 0;
        // leftSpeed  = BASE_SPEED;
        // rightSpeed = BASE_SPEED;
        leftSpeed  = -TURN_INNER;
        rightSpeed = TURN_OUTER;
      } else if (rightCornerTicks > 0 || leftCornerTicks > 0) {
        lastTurnDir = (rightCornerTicks > 0 || leftCornerTicks > 0);  //This line added
        lastWasEdge = true;                                           //This line added
        leftSpeed  = MIN_CRUISE;
        rightSpeed = MIN_CRUISE;
      } else if (linePresent) {
        lastPosition = weightedSum / total;
        error = lastPosition - 2000;

        if (lostStartMs != 0) {
          previousError = error;
          lostStartMs = 0;
        }                               //This line added

        if (b[4] && !b[0])                lastTurnDir =  1;
        else if (b[0] && !b[4])           lastTurnDir = -1;
        else if (abs(error) > 450)        lastTurnDir = (error > 0) ? 1 : -1;
        lastWasEdge = (b[0] || b[4] || abs(error) > 850);           //This line added

        integral = constrain(integral + error, -8000L, 8000L);
        long derivative = error - previousError;
        previousError = error;

        int correction = (int)(kp * error + ki * integral + kd * derivative) ;
        int dynamicBase = constrain(BASE_SPEED - (int)(abs(error) / 22), MIN_CRUISE, BASE_SPEED);              //was 35

        leftSpeed  = constrain(dynamicBase + correction, MIN_SPEED, MAX_SPEED);
        rightSpeed = constrain(dynamicBase - correction, MIN_SPEED, MAX_SPEED);
      } else {
        if (lostStartMs == 0) lostStartMs = now;
        if (!lastWasEdge && !onGreyFloor && (now - lostStartMs) < 400) {
          leftSpeed = BASE_SPEED;
          rightSpeed = BASE_SPEED;         //Added this line
        } else {
          state = STATE_RECOVER;
          integral = 0;
          previousError = 0;
          leftSpeed  =  lastTurnDir * RECOVER_SPEED;
          rightSpeed = -lastTurnDir * RECOVER_SPEED;
        }
      }
      break;
    }

    case STATE_TURN_RIGHT: {
      unsigned long elapsed = now - turnStartMs;

      if(!b[4] || elapsed >= 200) {
        turnCleared = true;
      }
      
    if (allWhite && now > STARTUP_IGNORE_MS && (now - allWhiteStartMs) >= TURN_END_ABORT_MS){
      state = STATE_FOLLOW;
      lastTurnEndMs = now;
      allWhiteStartMs = now;
      previousError = 0;
      integral = 0;
      leftSpeed = BASE_SPEED;
      rightSpeed = BASE_SPEED;
    } else if (turnCleared && elapsed >= MIN_TURN_MS && !onGreyFloor && b[2] && !b[4]) {
        state = STATE_FOLLOW;
        lastTurnEndMs = now;
        previousError = 1000;          //was 0
        integral = 0;
        leftSpeed = MIN_CRUISE;
        rightSpeed = MIN_CRUISE;
      } else if (elapsed > MAX_TURN_MS) {
        state = STATE_RECOVER;
      } else {
        leftSpeed = TURN_OUTER;
        rightSpeed = -TURN_INNER;
      }
      break;
    }

    case STATE_TURN_LEFT: {
      unsigned long elapsed = now - turnStartMs;

      if (!b[0] || elapsed >=200) {
        turnCleared = true;
      }
      
    if (allWhite && now > STARTUP_IGNORE_MS && (now - allWhiteStartMs) >= TURN_END_ABORT_MS){
      state = STATE_FOLLOW;
      lastTurnEndMs = now;
      allWhiteStartMs = now;
      previousError = 0;
      integral = 0;
      leftSpeed = BASE_SPEED;
      rightSpeed = BASE_SPEED;
      } else if (turnCleared && elapsed >= MIN_TURN_MS && !onGreyFloor && b[2] && !b[0]) {
        state = STATE_FOLLOW;
        lastTurnEndMs = now;
        previousError = -1000;          //was 0
        integral = 0;
        leftSpeed  = MIN_CRUISE;
        rightSpeed = MIN_CRUISE;
      } else if (elapsed > MAX_TURN_MS) {
        state = STATE_RECOVER;
      } else {
        leftSpeed  = -TURN_INNER;
        rightSpeed =  TURN_OUTER;
      }
      break;
    }

    case STATE_RECOVER: {
      if (!onGreyFloor && (b[1] || b[2] || b[3])) {
        state = STATE_FOLLOW;
        previousError = 0;
        integral = 0;
        leftSpeed  = MIN_CRUISE;
        rightSpeed = MIN_CRUISE;
      } else {
        leftSpeed  =  lastTurnDir * RECOVER_SPEED;
        rightSpeed = -lastTurnDir * RECOVER_SPEED;
      }
      break;
    }

    // case STATE_PROBE: {
    //   if (b[3] && b[4]) probeSawRight = true;
    //   if (b[0] && b[1]) probeSawLeft = true;

    //   if (allWhite) {
    //     if (now > STARTUP_IGNORE_MS && (now - allWhiteStartMs) >= END_HOLD_MS) {
    //       state = STATE_STOP;
    //       leftSpeed = 0;
    //       rightSpeed = 0;
    //     } else {
    //       leftSpeed = BASE_SPEED;
    //       rightSpeed = BASE_SPEED;
    //     }
    //     break;
    //   }

    //   if (now - probeStartMs >= PROBE_MS) {
    //     bool straightAhead = !onGreyFloor && (b[1] || b[2] || b[3] );
    //     if (straightAhead) {
    //       state = STATE_FOLLOW;
    //       lastTurnEndMs = now;
    //       previousError = 0;
    //       integral = 0;
    //       leftSpeed = BASE_SPEED;
    //       rightSpeed = BASE_SPEED;
    //     } else if (probeSawRight && !probeSawLeft) {
    //       startTurn (STATE_TURN_RIGHT, now);
    //       leftSpeed = TURN_OUTER;
    //       rightSpeed = -TURN_INNER;
    //     } else if (probeSawLeft && !probeSawRight) {
    //       startTurn (STATE_TURN_LEFT, now);
    //       leftSpeed = -TURN_INNER;
    //       rightSpeed = TURN_OUTER;
    //     } else {
    //       startTurn (STATE_TURN_RIGHT, now);
    //       leftSpeed = TURN_OUTER;
    //       rightSpeed = -TURN_INNER;
    //     }
    //   } else {
    //     leftSpeed = BASE_SPEED;
    //     rightSpeed = BASE_SPEED;
    //   }
    //   break;
    // }

    case STATE_STOP: {
      leftSpeed = 0;
      rightSpeed = 0;
      break;
    }
  }

  setMotors(leftSpeed, rightSpeed);

  if (now - lastPrintMs >= 50) {
    lastPrintMs = now;
    Serial.print(" st: ");
    Serial.print(state);
    Serial.print(" b: ");
    for (int i = 0; i < 5; i++) Serial.print(b[i] ? '1' : '0');
    Serial.print(" err: ");
    Serial.print(error);
    Serial.print(" L: ");
    Serial.print(leftSpeed);
    Serial.print(" R: ");
    Serial.println(rightSpeed);   
  }

  delay(1);
}




