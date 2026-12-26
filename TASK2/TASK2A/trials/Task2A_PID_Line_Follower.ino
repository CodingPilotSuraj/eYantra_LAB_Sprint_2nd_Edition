/*
  eLSI-Sprint-2 | Task 2A: Closed-loop PID line following

  Integrated from the uploaded:
    - Task 1A: TB6612FNG motor driver / setMotors()
    - Task 1B: TLC1543 ADC / adcTransfer() / readSensors()

  IMPORTANT BEFORE RUNNING:
    1. Measure each sensor's raw BLACK and WHITE values.
    2. Replace sensorMin[] and sensorMax[] below with those measured values.
    3. Confirm the TLC1543 channel order and motor steering direction in the simulator.
    4. Start with a low BASE_SPEED and tune Kp, Kd gradually.

  White line is treated as HIGH after calibration (0=black, 1000=white).
*/

#include <stdint.h>

// ============================================================
// 1. TASK 1A: TB6612FNG MOTOR DRIVER PINS
// ============================================================
const int PWMA = 6;   // Left motor PWM (D6)
const int AIN1 = A1;  // Left motor direction
const int AIN2 = A0;

const int PWMB = 5;   // Right motor PWM (D5)
const int BIN1 = A2;  // Right motor direction
const int BIN2 = A3;

// Positive speed = forward, negative = backward, zero = stop.
void setMotors(int leftSpeed, int rightSpeed) {
  leftSpeed  = constrain(leftSpeed,  -255, 255);
  rightSpeed = constrain(rightSpeed, -255, 255);

  // Left motor direction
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

  // Right motor direction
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

// ============================================================
// 2. TASK 1B: TLC1543 ADC CONNECTIONS AND COMMUNICATION
// ============================================================
const uint8_t CS   = 10;
const uint8_t DOUT = 11;
const uint8_t ADDR = 12;
const uint8_t CLK  = 13;

uint16_t adcTransfer(uint8_t ch) {
  uint16_t val = 0;
  digitalWrite(CS, LOW);

  for (uint8_t i = 0; i < 10; i++) {
    digitalWrite(ADDR, (i < 4) ? ((ch >> (3 - i)) & 1) : LOW);
    val = (val << 1) | digitalRead(DOUT);
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }

  for (uint8_t i = 0; i < 2; i++) {
    digitalWrite(CLK, HIGH);
    digitalWrite(CLK, LOW);
  }

  digitalWrite(CS, HIGH);
  delayMicroseconds(25);
  return val;
}

// Preserve Task 1B's pipelined channel-read sequence.
// Returned array order: IR1, IR2, IR3, IR4, IR5 (channels 0..4).
void readRawSensors(uint16_t s[5]) {
  adcTransfer(0);       // Prime/discard first conversion, as in Task 1B
  s[0] = adcTransfer(1); // Previous conversion: channel 0 = IR1
  s[1] = adcTransfer(2); // Previous conversion: channel 1 = IR2
  s[2] = adcTransfer(3); // Previous conversion: channel 2 = IR3
  s[3] = adcTransfer(4); // Previous conversion: channel 3 = IR4
  s[4] = adcTransfer(0); // Previous conversion: channel 4 = IR5
}

// ============================================================
// 3. SENSOR CALIBRATION
// ============================================================
// PROVISIONAL values only. Replace with measured values for EACH sensor.
// sensorMin = raw reading on BLACK; sensorMax = raw reading on WHITE.
int sensorMin[5] = {100, 100, 100, 100, 100};
int sensorMax[5] = {1000, 1000, 1000, 1000, 1000};

uint16_t rawSensor[5];
int v[5];                 // Calibrated readings: 0=black, 1000=white

void readAndCalibrateSensors() {
  readRawSensors(rawSensor);

  for (int i = 0; i < 5; i++) {
    long range = (long)sensorMax[i] - sensorMin[i];

    if (range <= 0) {
      v[i] = 0;  // Protect against invalid calibration values
    } else {
      long calibrated = ((long)rawSensor[i] - sensorMin[i]) * 1000L / range;
      v[i] = (int)constrain(calibrated, 0L, 1000L);
    }
  }
}

// ============================================================
// 4. WEIGHTED AVERAGE AND ERROR
// ============================================================
// Sensor weights: IR1=0, IR2=1000, IR3=2000, IR4=3000, IR5=4000.
const long CENTER_POSITION = 2000;
const long LINE_TOTAL_THRESHOLD = 300;

long lastPosition = CENTER_POSITION;
long error = 0;
long lastValidError = 0;
bool lineDetected = false;

long calculateError() {
  long weightedSum = 0;
  long total = 0;

  for (int i = 0; i < 5; i++) {
    weightedSum += (long)v[i] * (i * 1000L);
    total += v[i];
  }

  if (total > LINE_TOTAL_THRESHOLD) {
    lastPosition = weightedSum / total;
    lineDetected = true;
  } else {
    // No reliable line reading: retain the last known position.
    lineDetected = false;
  }

  return lastPosition - CENTER_POSITION;
}

// ============================================================
// 5. PID CONTROLLER
// ============================================================
// Initial tuning values from the assignment example; tune on the robot.
float Kp = 0.05;
float Ki = 0.0;
float Kd = 0.5;

const int BASE_SPEED = 100;  // Begin slowly; increase only after stable tuning.
long previousError = 0;
long integral = 0;
const long INTEGRAL_LIMIT = 10000;

float calculatePID(long currentError) {
  integral += currentError;
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  long derivative = currentError - previousError;
  previousError = currentError;

  float pTerm = Kp * currentError;
  float iTerm = Ki * integral;
  float dTerm = Kd * derivative;

  return pTerm + iTerm + dTerm;
}

// ============================================================
// 6. APPLY PID CORRECTION TO MOTORS
// ============================================================
void applyCorrection(float correction) {
  // Assignment convention: positive error -> left faster -> turn right.
  int leftSpeed  = (int)(BASE_SPEED + correction);
  int rightSpeed = (int)(BASE_SPEED - correction);

  leftSpeed  = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 255);

  setMotors(leftSpeed, rightSpeed);
}

// ============================================================
// 7. LINE-LOSS RECOVERY AT SHARP CORNERS
// ============================================================
void recoverLine() {
  // Search in the direction where the line was last seen.
  integral = 0;
  previousError = lastValidError;

  if (lastValidError < 0) {
    // Last seen on left: pivot/search left (verify direction in simulator).
    setMotors(55, 105);
  } else {
    // Last seen on right (or centre at startup): pivot/search right.
    setMotors(105, 55);
  }
}

// ============================================================
// 8. SETUP
// ============================================================
void setup() {
  Serial.begin(115200);

  // Task 1A motor pin initialization
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // Task 1B TLC1543 pin initialization
  pinMode(CS, OUTPUT);
  pinMode(DOUT, INPUT);
  pinMode(ADDR, OUTPUT);
  pinMode(CLK, OUTPUT);

  digitalWrite(CS, HIGH);
  digitalWrite(CLK, LOW);
  digitalWrite(ADDR, LOW);

  setMotors(0, 0);

  Serial.println("millis,error,IR1,IR2,IR3,IR4,IR5,lineDetected");
}

// ============================================================
// 9. MAIN CLOSED-LOOP PROGRAM
// ============================================================
void loop() {
  // Step 1: Read TLC1543 and calibrate all five sensor values.
  readAndCalibrateSensors();

  // Step 2: Find line position and calculate error from centre.
  error = calculateError();

  // Step 3: If line is lost at a corner, search toward last seen side.
  if (!lineDetected) {
    recoverLine();
  } else {
    // Step 4: Calculate PID correction.
    float correction = calculatePID(error);

    // Step 5: Apply correction to left and right motors.
    applyCorrection(correction);

    // Remember the last valid direction of the error.
    lastValidError = error;
  }

  // Step 6: Serial debugging/monitoring.
  Serial.print(millis()); Serial.print(',');
  Serial.print(error); Serial.print(',');
  for (int i = 0; i < 5; i++) {
    Serial.print(v[i]);
    Serial.print(',');
  }
  Serial.println(lineDetected ? 1 : 0);

  // Keep loop timing reasonably steady (D term is per loop).
  delay(5);
}
