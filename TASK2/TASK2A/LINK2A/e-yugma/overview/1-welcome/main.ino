/*
 * eLSI-Sprint-2 | Task 1A: Figure of eight with PWM          (50 marks)
 *
 * Write a program that drives the Spark around the green figure of eight
 * using only PWM and timing (the 8 is not on the floor: no sensors):
 *
 *   1. First the LEFT loop (curve left, anticlockwise), then the RIGHT loop
 *      (curve right, clockwise). Each loop: radius 25 cm. Band: 15 cm wide.
 *   2. Keep the robot's centre in the middle of the green band.
 *   3. Then stop the motors.
 *
 * Motor driver (TB6612FNG):
 *   Left  motor:  PWMA = D6,  AIN1 = A1, AIN2 = A0
 *   Right motor:  PWMB = D5,  BIN1 = A2, BIN2 = A3
 *   Forward: IN1 = LOW, IN2 = HIGH.   Speed: analogWrite(PWMx, 0..255).
 *
 * Turning: the robot curves toward the slower wheel. Find the duties and the
 * times by experiment, changing one thing at a time.
 *
 * The Instructions tab has the full rules and the grading table.
 */

// Pins (TB6612FNG motor driver):
//   Left motor:   PWMA = D6 (speed, analogWrite)   AIN1 = A1, AIN2 = A0 (direction)
//   Right motor:  PWMB = D5 (speed, analogWrite)   BIN1 = A2, BIN2 = A3 (direction)
//   Forward: IN1 = LOW, IN2 = HIGH.   Duty: 0 = stopped ... 255 = full speed.


// Moto A(Left) pin Definitions
const int PWMA = 6; // D6
const int AIN1 = A1;
const int AIN2 = A0;


// Moto B(Right) pin Definitions
const int PWMB = 5; // D5
const int BIN1 = A2;
const int BIN2 = A3;


// Helper function to control both motors easily
// Positive speed = forward, Negative speed = Backward, 0 = stop

void setMotors(int leftSpeed, int rightSpeed){

  // Left Motor (A) Direction
  if (leftSpeed > 0){
    //left motor forward
    digitalWrite(AIN1,LOW);
    digitalWrite(AIN2,HIGH);
    
  } else if (leftSpeed < 0) {
    // left motor backward
    digitalWrite(AIN1,HIGH);
    digitalWrite(AIN2,LOW);
    leftSpeed = -leftSpeed;
    
  } else {
    //left motor free

    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
  }

  

  // Right Motor (B) Direction
  if (rightSpeed > 0){
    //right motor forward
    digitalWrite(BIN1,LOW);
    digitalWrite(BIN2,HIGH);
    
  } else if (rightSpeed < 0) {
    // right motor backward
    digitalWrite(BIN1,HIGH);
    digitalWrite(BIN2,LOW);
    rightSpeed = -rightSpeed;
    
  } else {
    //right motor free

    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
  }


  // Constraints PWM values between 0 and 255 abd apply speed
  analogWrite(PWMA, constrain(leftSpeed, 0, 255));
  analogWrite(PWMB, constrain(rightSpeed, 0, 255));
  
}

void stop(){
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  delay(100);
  // digitalWrite(BIN1, LOW);
  // digitalWrite(BIN2, LOW);
  // digitalWrite(AIN1, LOW);
  // digitalWrite(AIN2, LOW);

  
}

void setup(){

  // Initialize motor for debugging
  Serial.begin(9600);

  // Set all motor control pins as outputs
  // left motor 
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  // right motor 
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);



  const int lSpeed = 155; // for matching 25cm radious
  const int rSpeed = 195; // time in ms for complete circle
  const int waitTime = 2140; // in ms
  
  // left loop anticlock wise
  // left wheel slower than right weel
  Serial.println("Starting left loop....");
  setMotors(lSpeed, rSpeed); 
  delay(waitTime); 

  stop();
  
  // right loop anticlock wise
  // right wheel slower than left weel
  Serial.println("Starting right loop....");
  setMotors(rSpeed, lSpeed); 
  delay(waitTime); 

  stop();
  
}

void loop(){
  // delay (100);
}